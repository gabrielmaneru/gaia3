#include "modelEditor.h"

#include "components/previewModelComponent.h"
#include "gmodelFile.h"
#include "modelOperations.h"
#include "panelWidgets.h"
#include "polygonPrimitives.h"

#include <app/app.h>
#include <app/components/cameraComponent.h>
#include <app/components/lightComponent.h>
#include <app/components/modelComponent.h>
#include <app/editor/editorIcons.h>
#include <app/editor/editorStyle.h>
#include <app/editor/inspector.h>
#include <core/editor/debugDraw.h>
#include <core/gfx/material.h>
#include <core/gfx/model.h>
#include <core/gfx/shader.h>
#include <core/gfx/texture.h>
#include <core/math/conversions.h>
#include <core/math/geometry/polygon.h>
#include <core/math/geometry/raycast.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrix.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/objFile.h>
#include <core/platform/input.h>
#include <core/system/log.h>
#include <core/system/resourceManager.h>
#include <core/system/time.h>
#include <core/utils/color.h>
#include <core/utils/containers.h>

#include <imgui.h>
#include <imgui_internal.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

using namespace EditorStyle;
using namespace PanelWidgets;

namespace
{
constexpr const char* kModelWindow      = "Model";
constexpr const char* kInspectorWindow  = "Inspector";
constexpr const char* kStatisticsWindow = "Statistics";
constexpr const char* kAssetWindow      = "Asset";

constexpr const char* kGroundModel = "plane";

// Note: High up and to one side, so the shapes can be seen well
const Vec3 kSunDirection = Normalize( Vec3( 0.4f, -0.8f, 0.6f ) );

// Note: The bounds of the mesh, or of one of its sub-meshes when subMeshIndex isn't -1
BoundingBox GetSelectionBoundingVolume( const ModelDrawData& data, int meshIndex, int subMeshIndex )
{
	if( meshIndex < 0 )
		return BoundingBox();

	return subMeshIndex < 0 ? data.Editor_GetMeshBoundingVolume( meshIndex ) : data.Editor_GetSubMeshBoundingVolume( meshIndex, subMeshIndex );
}

u64 GetMeshTriangleCount( const MeshData& mesh )
{
	u64 indexCount = 0;
	for( const SubMeshData& subMesh : mesh.subMeshes )
	{
		indexCount += subMesh.indexCount;
	}
	return indexCount / 3;
}

// Note: Saving replaces the extension of the name with .gmodel. Exporting only adds one when there is none
std::string GetModelPath( const EditableModel& model, const std::string& folder, std::string_view name, bool bGModel )
{
	const ResourceManager& manager = App::GetSession().GetResourceManager();
	std::filesystem::path  path( name );
	if( bGModel || !path.has_extension() )
	{
		path.replace_extension( bGModel ? ".gmodel" : ".fbx" );
	}
	return bGModel ? AssetFolders::GetSavePath<GModel>( manager, path.string(), folder, model.GetPath() ) : AssetFolders::GetSavePath<Model>( manager, path.string(), folder, model.GetPath() );
}

bool IsObj( const std::string& path )
{
	const std::string extension = std::filesystem::path( path ).extension().string();
	return extension == ".obj" || extension == ".OBJ";
}

constexpr const char* kNewSkeletonPopup    = "New Skeleton File";
constexpr const char* kLockedSkeletonPopup = "The Skeleton Is Locked";

// Note: Creates the folder when the project doesn't have one for its models yet
bool MakeParentFolder( const std::string& path )
{
	std::error_code error;
	std::filesystem::create_directories( std::filesystem::path( path ).parent_path(), error );
	if( error )
	{
		GAIA_ERROR( "Model Editor: can't make the folder of {}, {}", path, error.message() );
	}
	return !error;
}

// Note: Lists the files under the name of their folder, and returns the path of the one that was clicked
template <typename TResource>
std::string DrawFileItems()
{
	std::string                     picked;
	const ResourceManager&          manager = App::GetSession().GetResourceManager();
	const std::vector<std::string>& folders = manager.GetFolders();
	for( auto folder = folders.rbegin(); folder != folders.rend(); ++folder )
	{
		const std::vector<ResourceFile> files = manager.Editor_GetFiles<TResource>( *folder );
		if( files.empty() )
			continue;

		ImGui::SeparatorText( AssetFolders::GetName( *folder ).c_str() );
		for( const ResourceFile& file : files )
		{
			ImGui::PushID( file.path.c_str() );
			picked = ImGui::MenuItem( file.name.c_str() ) ? file.path : picked;
			ImGui::SetItemTooltip( "%s", file.path.c_str() );
			ImGui::PopID();
		}
	}
	return picked;
}

// Note: Leaves only the value in the sorted selection. With bToggle, adds it or removes it instead
template <typename T>
void ToggleSelected( std::vector<T>& selection, const T& value, bool bToggle )
{
	if( !bToggle )
	{
		selection = { value };
		return;
	}

	const auto valueIt = std::lower_bound( selection.begin(), selection.end(), value );
	if( valueIt != selection.end() && *valueIt == value )
	{
		selection.erase( valueIt );
	}
	else
	{
		selection.insert( valueIt, value );
	}
}

// Note: When how is 0 found replaces the sorted selection, when it is 1 found is added, and when it is -1 found is removed
template <typename T>
void CombineSelected( std::vector<T>& selection, std::vector<T> found, int how )
{
	if( how < 0 )
	{
		std::sort( found.begin(), found.end() );
		std::erase_if( selection, [&]( const T& value ) { return std::binary_search( found.begin(), found.end(), value ); } );
		return;
	}

	// Note: Joins both lists, and then removes the repeated values
	if( how == 0 )
	{
		selection.clear();
	}
	selection.insert( selection.end(), found.begin(), found.end() );
	SortUnique( selection );
}

// Note: The weights are part of the geometry, so a primitive becomes a plain mesh
bool SetWeightOf( EditableModelSource& source, u32 meshIndex, const std::vector<u32>& positions, u32 bone, float weight )
{
	if( !ModelOperations::SetBoneWeight( source, meshIndex, positions, bone, weight ) )
		return false;

	source.MakeEditable( meshIndex );
	return true;
}

// Note: Draws an open eye while the mesh is shown, and a dimmed one with a line across while it is hidden. Returns true when it is clicked
bool DrawEyeButton( bool bShown )
{
	const float  size    = ImGui::GetFrameHeight();
	const bool   bPushed = ImGui::InvisibleButton( "eye", ImVec2( size, size ) );
	const ImVec2 from    = ImGui::GetItemRectMin();
	const ImVec4 color   = ImGui::GetStyleColorVec4( bShown || ImGui::IsItemHovered() ? ImGuiCol_Text : ImGuiCol_TextDisabled );
	EditorIcons::Draw( ImGui::GetWindowDrawList(), bShown ? EditorIcon::Shown : EditorIcon::Hidden, Vec2( from.x + size * 0.5f, from.y + size * 0.5f ), size * 0.85f, color );
	return bPushed;
}

// Note: Counts the positions with a weight on that bone of the skin
u64 CountMovedVertices( const PolygonMesh& mesh, u32 skinBone )
{
	u64 count = 0;
	for( const std::vector<VertexWeight>& weights : mesh.weights )
	{
		if( std::any_of( weights.begin(), weights.end(), [skinBone]( const VertexWeight& weight ) { return weight.bone == skinBone && weight.weight > 0.0f; } ) )
		{
			++count;
		}
	}
	return count;
}

// Note: A small button with the accent color while bOn
bool ToggleButton( const char* label, bool bOn, const char* tooltip )
{
	ImGui::PushStyleColor( ImGuiCol_Button, bOn ? kColorAccent : ImGui::GetStyleColorVec4( ImGuiCol_Button ) );
	const bool bPressed = ImGui::SmallButton( label );
	ImGui::PopStyleColor();
	ShowTooltip( tooltip );
	return bPressed;
}

// Note: Draws the gray header of a section of the Inspector. Returns false while the section is closed
bool BeginSection( const char* title )
{
	PushGrayHeaders();
	const bool bOpen = ImGui::CollapsingHeader( title, ImGuiTreeNodeFlags_DefaultOpen );
	PopGrayHeaders();
	return bOpen;
}

// Note: What the gizmo changed first, for the name of the undo step
const char* GetGizmoVerb( const ScaledTransform& from, const ScaledTransform& to )
{
	if( !( to.rotation == from.rotation ) )
		return "Rotate";

	return to.scale == from.scale ? "Move" : "Scale";
}

// Note: A small wire cube. Its size is a part of the distance to the eye, so it looks the same at any distance
void DrawPointBox( const Vec3& point, const Vec3& eye, float share, const Color& color, bool bDepthTest )
{
	const Vec3  half( Scalar( Max( point.Distance( eye ), eps_6 ) * share ) );
	BoundingBox box;
	box.Add( point - half );
	box.Add( point + half );
	debugDraw::DrawBox( box, Matrix44(), color, bDepthTest );
}
} // namespace

ModelEditor::ModelEditor( const EditorConfig& config )
    : EditorShell( config )
{
	CreatePreviewScene();
}

ModelEditor::~ModelEditor()
{
	// Note: The preview still points to the model, but it draws nothing once the model is released
	if( Entity* modelEntity = FindPreviewEntity( m_ModelId ) )
	{
		if( PreviewModelComponent* preview = modelEntity->GetComponent<PreviewModelComponent>() )
		{
			preview->SetModel( nullptr );
		}
	}
}

bool ModelEditor::OpenModel( std::string_view modelName )
{
	ResourceManager& resources = App::GetSession().GetResourceManager();
	shared<Resource> resource  = resources.FindResource<GModel>( modelName );
	if( resource == nullptr )
	{
		resource = resources.FindResource<Model>( modelName );
	}
	if( resource == nullptr )
	{
		GAIA_ERROR( "Model Editor: there is no model called {} in any assets folder", modelName );
		return false;
	}
	return OpenFile( resource->GetPath() );
}

bool ModelEditor::SaveModelAs( std::string_view name, const std::string& folder )
{
	const std::string path = GetModelPath( m_Model, folder, name, true );
	if( !MakeParentFolder( path ) || !m_Model.SaveAs( path ) )
		return false;

	App::GetSession().GetResourceManager().Editor_AddFile( path );
	return true;
}

bool ModelEditor::ExportModel( std::string_view name, const std::string& folder )
{
	const std::string path = GetModelPath( m_Model, folder, name, false );
	if( !MakeParentFolder( path ) || !m_Model.Export( path, m_bExportClips ) )
		return false;

	ResourceManager& resources = App::GetSession().GetResourceManager();
	resources.Editor_AddFile( path );
	std::string missing;
	for( const AssetFolders::MissingFile& file : AssetFolders::FindMissingFiles( resources, m_Model.GetSource(), IsObj( path ), folder ) )
	{
		missing += "\n  " + file.name + ", in " + AssetFolders::GetName( file.folder );
	}
	if( !missing.empty() )
	{
		GAIA_WARN( "Model Editor: {} needs files that aren't in {} or the engine's assets:{}", path, AssetFolders::GetName( folder ), missing );
	}
	return true;
}
bool ModelEditor::OpenFile( std::string_view path )
{
	const bool bGModel = std::filesystem::path( path ).extension() == ".gmodel";
	if( !( bGModel ? m_Model.Load( path ) : m_Model.Import( path ) ) )
		return false;

	SelectOnly( -1 );
	SetPendingTransform( ScaledTransform() );
	ShowModel();
	if( m_bFrameOnOpen )
	{
		FrameModel();
	}
	return true;
}

void ModelEditor::NewModel()
{
	m_Model.Clear();
	SelectOnly( -1 );
	SetPendingTransform( ScaledTransform() );
	ShowModel();
}

void ModelEditor::FrameModel()
{
	Entity*           camera         = FindPreviewEntity( m_CameraId );
	const BoundingBox boundingVolume = GetShownBoundingVolume();
	if( camera == nullptr || boundingVolume.IsEmpty() )
		return;

	if( OrbitCameraComponent* orbit = camera->GetComponent<OrbitCameraComponent>() )
	{
		orbit->Editor_Frame( boundingVolume );
		m_OrbitDistance = orbit->GetDistance();
	}

	if( FreeCameraComponent* free = camera->GetComponent<FreeCameraComponent>() )
	{
		m_OrbitDistance = OrbitCameraComponent::Editor_GetFramingDistance( boundingVolume, free->GetHorizontalFOV() );
		camera->SetPosition( boundingVolume.GetCenter() - camera->GetRotation().Rotate( Vec3::V_Front ) * Scalar( m_OrbitDistance ) );
		FitFreeCamera( *free );
	}
}

void ModelEditor::FitFreeCamera( FreeCameraComponent& free ) const
{
	// Note: Follows the distance of the orbit camera. The speed doesn't, as a model in centimeters should be resized in the Asset tab
	free.SetNearPlane( m_OrbitDistance * 0.001f );
	free.SetFarPlane( m_OrbitDistance * 100.0f );
}

void ModelEditor::SetCameraMode( CameraMode mode )
{
	Entity* camera = FindPreviewEntity( m_CameraId );
	if( camera == nullptr || mode == m_CameraMode )
		return;

	if( mode == CameraMode::Free )
	{
		// Note: The free camera takes its angles from the entity, which the orbit camera left looking the same way
		const OrbitCameraComponent* orbit = camera->GetComponent<OrbitCameraComponent>();
		const float                 fov   = orbit != nullptr ? orbit->GetHorizontalFOV() : 70.0f;
		m_OrbitDistance                   = orbit != nullptr ? orbit->GetDistance() : m_OrbitDistance;
		camera->RemoveComponent<OrbitCameraComponent>();

		shared<FreeCameraComponent> free = camera->AddComponent<FreeCameraComponent>();
		free->SetHorizontalFOV( fov );
		FitFreeCamera( *free );
	}
	else
	{
		const FreeCameraComponent* free      = camera->GetComponent<FreeCameraComponent>();
		const float                fov       = free != nullptr ? free->GetHorizontalFOV() : 70.0f;
		const Vec3                 position  = camera->GetPosition();
		const Vec3                 direction = camera->GetRotation().Rotate( Vec3::V_Front );
		camera->RemoveComponent<FreeCameraComponent>();

		shared<OrbitCameraComponent> orbit = camera->AddComponent<OrbitCameraComponent>();
		orbit->SetHorizontalFOV( fov );
		orbit->Editor_LookFrom( position, direction, m_OrbitDistance );
	}

	m_CameraMode        = mode;
	m_View              = ViewPreset::User;
	m_bAutoOrthographic = false;
	PlaceSunAndGround();
}

OrbitCameraComponent* ModelEditor::GetOrbitCamera() const
{
	Entity* camera = FindPreviewEntity( m_CameraId );
	return camera != nullptr ? camera->GetComponent<OrbitCameraComponent>() : nullptr;
}

bool ModelEditor::IsOrthographic() const
{
	const OrbitCameraComponent* orbit = GetOrbitCamera();
	return orbit != nullptr && orbit->IsOrthographic();
}

void ModelEditor::SetView( ViewPreset view )
{
	SetCameraMode( CameraMode::Orbit );
	OrbitCameraComponent* orbit = GetOrbitCamera();
	if( orbit == nullptr || view == ViewPreset::User )
		return;

	float yaw   = 0.0f;
	float pitch = 0.0f;
	ViewPresets::GetAngles( view, yaw, pitch );
	orbit->SetOrbit( orbit->GetTarget(), orbit->GetDistance(), yaw, pitch );
	if( !orbit->IsOrthographic() )
	{
		orbit->SetOrthographic( true );
		m_bAutoOrthographic = true;
	}
	m_View = view;
	PlaceSunAndGround();
}

void ModelEditor::ToggleOrthographic()
{
	SetCameraMode( CameraMode::Orbit );
	if( OrbitCameraComponent* orbit = GetOrbitCamera() )
	{
		orbit->SetOrthographic( !orbit->IsOrthographic() );
		m_View              = ViewPresets::Find( orbit->GetYaw(), orbit->GetPitch() );
		m_bAutoOrthographic = false;
	}
	PlaceSunAndGround();
}

void ModelEditor::UpdateView()
{
	OrbitCameraComponent* orbit = GetOrbitCamera();
	if( orbit == nullptr || m_View == ViewPreset::User || ViewPresets::Find( orbit->GetYaw(), orbit->GetPitch() ) == m_View )
		return;

	m_View = ViewPreset::User;
	if( m_bAutoOrthographic )
	{
		orbit->SetOrthographic( false );
		m_bAutoOrthographic = false;
		PlaceSunAndGround();
	}
}

void ModelEditor::OnModelEdited()
{
	ClampSelection();
	ShowModel();
}

bool ModelEditor::ApplyEdit( std::string_view label, const std::function<bool( EditableModelSource& )>& edit )
{
	if( !m_Model.Apply( label, edit ) )
		return false;

	FollowMovedBones();
	OnModelEdited();
	return true;
}

bool ModelEditor::ApplyGeometryEdit( std::string_view label, int bone, const std::function<bool( PolygonMesh& )>& edit )
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	if( meshIndex < 0 )
		return false;

	// Note: A primitive becomes a plain mesh when its geometry changes
	return ApplyEdit( label, [meshIndex, &edit]( EditableModelSource& source ) {
		if( !edit( source.meshes[meshIndex].geometry ) )
			return false;

		source.MakeEditable( static_cast<u32>( meshIndex ) );
		return true;
	} );
}

bool ModelEditor::ApplyToEveryGeometry( std::string_view label, const std::function<bool( PolygonMesh& )>& edit )
{
	// Note: Only the primitives that change become plain meshes
	return ApplyEdit( label, [&edit]( EditableModelSource& source ) {
		bool bChanged = false;
		for( u32 meshIndex = 0; meshIndex < source.meshes.size(); ++meshIndex )
		{
			if( edit( source.meshes[meshIndex].geometry ) )
			{
				source.MakeEditable( meshIndex );
				bChanged = true;
			}
		}
		return bChanged;
	} );
}

const PolygonMesh* ModelEditor::GetSelectedGeometry() const
{
	return m_Model.GetBoneGeometry( m_SelectedBone );
}

const MeshData* ModelEditor::GetDrawMesh( int bone ) const
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	return meshIndex >= 0 ? &m_Model.GetDrawData().meshes[meshIndex] : nullptr;
}

Matrix44 ModelEditor::GetSelectedBoneMatrix() const
{
	return GetBoneDrawMatrix( m_SelectedBone );
}

Matrix44 ModelEditor::GetBoneDrawMatrix( int bone ) const
{
	// Note: The geometry of a mesh is in the space of its bone
	const Matrix44 pending = GetMatrix44FromScaledTransform( GetPendingTransform() );
	return bone >= 0 ? pending * m_Model.GetSource().GetBoneMatrix( static_cast<u32>( bone ) ) : pending;
}

bool ModelEditor::Undo()
{
	if( !m_Model.Undo() )
		return false;

	FollowMovedBones();
	OnModelEdited();
	return true;
}

bool ModelEditor::Redo()
{
	if( !m_Model.Redo() )
		return false;

	FollowMovedBones();
	OnModelEdited();
	return true;
}

bool ModelEditor::ApplyPendingTransform()
{
	const ScaledTransform pending = GetPendingTransform();
	if( pending.IsIdentity() )
		return false;

	const Matrix44 matrix = GetMatrix44FromScaledTransform( pending );
	SetPendingTransform( ScaledTransform() );
	return ApplyEdit( "Apply Transform", [&matrix]( EditableModelSource& source ) {
		source.Transform( matrix );
		return true;
	} );
}

std::vector<u32> ModelEditor::GetSelectedPositions() const
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	if( geometry == nullptr || m_EditorMode == EditorMode::Object )
		return {};

	// Note: The elements of the active mesh. The whole mesh or sub-mesh only counts while no other mesh has elements selected
	const ElementSelection active{ m_SelectedVertices, m_SelectedEdges, m_SelectedFaces };
	if( active.IsEmpty() )
		return m_OtherElements.empty() ? ModelSelection::GetMeshPositions( *geometry, m_SelectedSubMesh ) : std::vector<u32>();

	return GetElementPositions( m_SelectedBone, active );
}

bool ModelEditor::GetGizmoTarget( ScaledTransform& outTransform ) const
{
	if( m_ColliderPanel.GetGizmoTarget( GetMatrix44FromScaledTransform( GetPendingTransform() ), outTransform ) )
		return true;

	if( m_Model.IsLiveEditing() || m_bPoseDragging )
	{
		outTransform = m_SelectionDrag.current;
		return true;
	}

	if( m_Model.IsEmpty() && m_SelectedBone < 0 )
		return false;

	// Note: While a clip is shown, the gizmo only sets keys. Several bones turn around their middle
	if( MovesSelectedBone() )
	{
		const Matrix44         pending = GetMatrix44FromScaledTransform( GetPendingTransform() );
		const std::vector<u32> bones   = GetMovedBones();
		if( m_AnimationPanel.IsClipShown() && !m_AnimationPanel.CanAutoKey( bones ) )
			return false;

		Vec3 center = Vec3::V_Zero;
		for( const u32 bone : bones )
		{
			center += Vec3( ( pending * m_AnimationPanel.GetPosedObjectMatrix( bone ) ).col[3] );
		}
		const Matrix44 active = pending * m_AnimationPanel.GetPosedObjectMatrix( static_cast<u32>( m_SelectedBone ) );
		outTransform          = ScaledTransform( center * Scalar( 1.0f / static_cast<float>( bones.size() ) ), bones.size() == 1 ? GetScaledTransformFromMatrix44( active ).rotation : Quat(), Vec3::V_One );
		return true;
	}

	if( m_Model.IsEmpty() )
		return false;

	// Note: The gizmo is in the middle of the selected vertices of all the meshes
	std::vector<Vec3> points;
	for( const auto& [bone, positions] : GetMovedPositions() )
	{
		const Matrix44     matrix = GetBoneDrawMatrix( bone );
		const PolygonMesh& mesh   = *m_Model.GetBoneGeometry( bone );
		for( const u32 position : positions )
		{
			points.push_back( TransformPoint( matrix, mesh.positions[position] ) );
		}
	}
	// Note: In Local space the gizmo turns with the active mesh, like Blender's Local orientation in Edit mode
	const bool bLocal = GetGizmo().GetSpace() == GizmoSpace::Local && m_SelectedBone >= 0;
	const Quat facing = bLocal ? GetScaledTransformFromMatrix44( GetBoneDrawMatrix( m_SelectedBone ) ).rotation : Quat();
	outTransform      = points.empty() ? GetPendingTransform() : ScaledTransform( GetCentroid( points ), facing, Vec3::V_One );
	return true;
}

std::vector<std::pair<int, std::vector<u32>>> ModelEditor::GetMovedPositions() const
{
	// Note: Every mesh with selected elements, or the whole active mesh or sub-mesh when there are none
	std::vector<std::pair<int, std::vector<u32>>> moved;
	if( m_EditorMode != EditorMode::Edit )
		return moved;

	for( const auto& [bone, elements] : GetElementMeshes() )
	{
		moved.emplace_back( bone, GetElementPositions( bone, elements ) );
	}
	if( moved.empty() && !GetSelectedPositions().empty() )
	{
		moved.emplace_back( m_SelectedBone, GetSelectedPositions() );
	}
	return moved;
}

void ModelEditor::SetGizmoTarget( const ScaledTransform& transform )
{
	if( m_ColliderPanel.HasGizmoTarget() )
	{
		m_ColliderPanel.SetGizmoTarget( GetMatrix44FromScaledTransform( GetPendingTransform() ), transform );
		return;
	}

	if( MovesSelectedBone() )
	{
		if( !m_Model.IsLiveEditing() && !m_bPoseDragging )
		{
			GetGizmoTarget( m_SelectionDrag.start );
			m_SelectionDrag.bones = GetMovedBones();
			m_SelectionDrag.startBoneMatrices.clear();
			for( const u32 bone : m_SelectionDrag.bones )
			{
				m_SelectionDrag.startBoneMatrices.push_back( m_AnimationPanel.GetPosedObjectMatrix( bone ) );
			}
		}

		// Note: Applies the move of the gizmo to where each bone started
		const ScaledTransform& start = m_SelectionDrag.start;
		if( m_bAffectPivotOnly && CanMovePivot() && m_SelectionDrag.bones.size() == 1 )
		{
			const Matrix44 pivot     = TransformInSpace( GetMatrix44FromScaledTransform( transform ) * Inverse( GetMatrix44FromScaledTransform( start ) ), GetMatrix44FromScaledTransform( GetPendingTransform() ) ) * m_SelectionDrag.startBoneMatrices[0];
			const u32      meshIndex = static_cast<u32>( m_Model.GetBoneMesh( m_SelectedBone ) );
			if( !m_Model.IsLiveEditing() )
			{
				m_Model.BeginLiveEdit( "Move Pivot" );
			}
			m_Model.UpdateLiveEdit( [meshIndex, &pivot]( EditableModelSource& source ) {
				if( ModelOperations::SetMeshPivot( source, meshIndex, pivot ) )
				{
					source.MakeEditable( meshIndex );
				}
			} );
			m_SelectionDrag.current = transform;
			return;
		}

		const char*           verb = GetGizmoVerb( start, transform );
		const Matrix44        move = TransformInSpace( GetMatrix44FromScaledTransform( transform ) * Inverse( GetMatrix44FromScaledTransform( start ) ), GetMatrix44FromScaledTransform( GetPendingTransform() ) );
		std::vector<Matrix44> matrices;
		for( const Matrix44& startMatrix : m_SelectionDrag.startBoneMatrices )
		{
			matrices.push_back( move * startMatrix );
		}
		MoveBones( m_SelectionDrag.bones, matrices, verb );
		m_SelectionDrag.current = transform;
		return;
	}

	if( !m_Model.IsLiveEditing() )
	{
		const std::vector<std::pair<int, std::vector<u32>>> moved = GetMovedPositions();
		if( moved.empty() )
		{
			SetPendingTransform( transform );
			return;
		}

		// Note: Each frame moves the vertices from where they started. A bone with a scale of 0 is left out, as its space has no inverse
		m_SelectionDrag.meshes.clear();
		for( const auto& [bone, positions] : moved )
		{
			SelectionDrag::Mesh dragged;
			dragged.matrix = GetBoneDrawMatrix( bone );
			if( !dragged.matrix.IsInvertible() )
				continue;

			const PolygonMesh& mesh = *m_Model.GetBoneGeometry( bone );
			dragged.meshIndex       = static_cast<u32>( m_Model.GetBoneMesh( bone ) );
			dragged.positions       = positions;
			dragged.polygons        = ModelSelection::GetPolygonsAtPositions( mesh, positions );
			for( const u32 position : positions )
			{
				dragged.startPositions.push_back( mesh.positions[position] );
			}
			m_SelectionDrag.meshes.push_back( std::move( dragged ) );
		}
		if( m_SelectionDrag.meshes.empty() )
			return;

		GetGizmoTarget( m_SelectionDrag.start );

		// Note: The name says what the first change did, like "Rotate Face"
		const ScaledTransform& start = m_SelectionDrag.start;
		const char*            verb  = GetGizmoVerb( start, transform );
		m_Model.BeginLiveEdit( std::string( verb ) + " " + ModelSelection::GetModeName( m_SelectionMode ) );
	}

	m_SelectionDrag.current = transform;

	// Note: Converts the move to the space of each mesh's bone
	const Matrix44 delta = GetMatrix44FromScaledTransform( transform ) * Inverse( GetMatrix44FromScaledTransform( m_SelectionDrag.start ) );
	const float    angle = m_AutoSmoothAngle;
	m_Model.UpdateLiveEdit( [this, &delta, angle]( EditableModelSource& source ) {
		for( const SelectionDrag::Mesh& dragged : m_SelectionDrag.meshes )
		{
			source.MakeEditable( dragged.meshIndex );
			const Matrix44 move = TransformInSpace( delta, dragged.matrix );
			PolygonMesh&   mesh = source.meshes[dragged.meshIndex].geometry;
			for( u64 i = 0; i < dragged.positions.size(); ++i )
			{
				mesh.positions[dragged.positions[i]] = TransformPoint( move, dragged.startPositions[i] );
			}

			// Note: Smooths the normals again as the vertices move, like Blender's Auto Smooth
			ModelOperations::AutoSmooth( mesh, angle, dragged.polygons );
		}
	} );
}

void ModelEditor::MoveBones( const std::vector<u32>& bones, const std::vector<Matrix44>& modelMatrices, const char* verb )
{
	if( bones.empty() )
		return;

	const Matrix44 world    = GetMatrix44FromScaledTransform( GetPendingTransform() ) * modelMatrices[0];
	m_SelectionDrag.current = ScaledTransform( Vec3( world.col[3] ), GetScaledTransformFromMatrix44( world ).rotation, Vec3::V_One );

	// Note: Only changes the test pose, which isn't an edit, so it isn't saved and can't be undone
	if( IsTestPosing() )
	{
		m_bPoseDragging = true;
		m_AnimationPanel.MoveTestBones( bones, modelMatrices );
		return;
	}

	const bool bKey = m_AnimationPanel.IsClipShown();
	if( !m_Model.IsLiveEditing() )
	{
		m_Model.BeginLiveEdit( std::string( verb ) + " " + GetMovedName( bones ) + ( bKey ? ", Auto Key" : "" ) );
	}
	if( bKey )
	{
		m_AnimationPanel.KeyBones( bones, modelMatrices );
		return;
	}
	m_Model.UpdateLiveEdit( [&bones, &modelMatrices]( ModelSource& source ) {
		for( u64 i = 0; i < bones.size(); ++i )
		{
			ModelOperations::SetBoneModelMatrix( source, bones[i], modelMatrices[i] );
		}
	} );
}

std::string ModelEditor::GetMovedName( const std::vector<u32>& bones ) const
{
	const int         first = static_cast<int>( bones[0] );
	const std::string kind  = GetBoneKind( first );
	if( bones.size() == 1 )
		return kind;

	return kind + ( m_Model.GetBoneMesh( first ) >= 0 ? "es" : "s" );
}

const char* ModelEditor::GetBoneKind( int bone ) const
{
	if( m_Model.GetBoneMesh( bone ) >= 0 )
		return "Mesh";

	return m_Model.GetSource().bones[bone].bJoint ? "Bone" : "Group";
}
void ModelEditor::CreatePreviewScene()
{
	Level* level = App::GetSession().GetCurrentLevel();
	if( level == nullptr )
	{
		GAIA_ERROR( "Model Editor: there is no level to preview models in" );
		return;
	}

	Entity* camera = level->CreateEntity( "Camera" );
	// Note: Looks at the front of the model from a bit to its right
	constexpr float kYaw   = 145.0f;
	constexpr float kPitch = -25.0f;

	shared<OrbitCameraComponent> orbit = camera->AddComponent<OrbitCameraComponent>();
	orbit->SetHorizontalFOV( 70.0f );
	orbit->SetOrbit( orbit->GetTarget(), orbit->GetDistance(), kYaw, kPitch );
	m_CameraId = camera->GetId();

	Entity* model = level->CreateEntity( "Model" );
	model->AddComponent<PreviewModelComponent>();
	m_ModelId = model->GetId();

	Entity* sun = level->CreateEntity( "Sun" );
	sun->SetRotation( MakeLookAtQuat( kSunDirection, Vec3::V_Up ) );
	shared<DirectionalLightComponent> sunLight = sun->AddComponent<DirectionalLightComponent>();
	sunLight->SetColor( Color( 1.0f, 0.95f, 0.85f ) );
	sunLight->SetIntensity( 1.0f );
	m_SunId = sun->GetId();

	Entity* ground = level->CreateEntity( "Ground" );
	ground->AddComponent<ModelComponent>()->SetModel( kGroundModel );
	m_GroundId = ground->GetId();

	PlaceSunAndGround();
}

void ModelEditor::ShowModel()
{
	if( Entity* modelEntity = FindPreviewEntity( m_ModelId ) )
	{
		if( PreviewModelComponent* preview = modelEntity->GetComponent<PreviewModelComponent>() )
		{
			preview->SetModel( m_Model.GetGpuModel() );
		}
	}

	PlaceSunAndGround();
}

void ModelEditor::PlaceSunAndGround()
{
	// Note: Without a model it uses a unit box, so the scene still has a ground
	BoundingBox placed = GetShownBoundingVolume();
	if( placed.IsEmpty() )
	{
		placed.Add( Vec3( -0.5f, 0.0f, -0.5f ) );
		placed.Add( Vec3( 0.5f, 1.0f, 0.5f ) );
	}

	const Vec3  center = placed.GetCenter();
	const float radius = Max( placed.GetRadius(), 0.01f );

	if( Entity* sun = FindPreviewEntity( m_SunId ) )
	{
		sun->SetPosition( center - kSunDirection * Scalar( radius * 2.0f ) );
		if( DirectionalLightComponent* sunLight = sun->GetComponent<DirectionalLightComponent>() )
		{
			sunLight->SetShadowSize( radius * 4.0f );
			sunLight->SetShadowDepth( radius * 4.0f );
		}
	}

	if( Entity* ground = FindPreviewEntity( m_GroundId ) )
	{
		ground->SetPosition( Vec3( center.x, placed.min.y, center.z ) );
		ground->SetScale( Vec3( radius * 4.0f, 1.0f, radius * 4.0f ) );
		if( ModelComponent* groundModel = ground->GetComponent<ModelComponent>() )
		{
			// Note: Orthographic views show the grid instead, as the ground would hide or cut the model there
			groundModel->SetModel( m_bShowGround && !IsOrthographic() ? kGroundModel : "" );
		}
	}
}

Entity* ModelEditor::FindPreviewEntity( u64 id ) const
{
	Level* level = App::GetSession().GetCurrentLevel();
	return level != nullptr ? level->FindEntity( id ) : nullptr;
}

ScaledTransform ModelEditor::GetPendingTransform() const
{
	const Entity* modelEntity = FindPreviewEntity( m_ModelId );
	return modelEntity != nullptr ? modelEntity->GetTransform() : ScaledTransform();
}

void ModelEditor::SetPendingTransform( const ScaledTransform& transform )
{
	// Note: A scale of 0 makes the model flat and can't be undone, so it isn't accepted
	if( !transform.IsInvertible() )
		return;

	if( Entity* modelEntity = FindPreviewEntity( m_ModelId ) )
	{
		modelEntity->SetTransform( transform );
	}

	PlaceSunAndGround();
}

BoundingBox ModelEditor::GetShownBoundingVolume() const
{
	return m_Model.GetDrawData().GetBoundingVolume().Transformed( GetMatrix44FromScaledTransform( GetPendingTransform() ) );
}

void ModelEditor::FollowMovedBones()
{
	if( !m_Model.HaveBonesMoved() )
		return;

	const auto followFn = [this]( int& bone ) { bone = bone >= 0 ? static_cast<int>( m_Model.GetNewBone( static_cast<u32>( bone ) ) ) : bone; };
	followFn( m_SelectedBone );
	followFn( m_WeightBone );
	for( int& bone : m_OtherSelectedBones )
	{
		followFn( bone );
	}

	std::map<int, ElementSelection> elements;
	for( auto& [bone, selection] : m_OtherElements )
	{
		elements[static_cast<int>( m_Model.GetNewBone( static_cast<u32>( bone ) ) )] = std::move( selection );
	}
	m_OtherElements = std::move( elements );

	m_BoneNameIndex = -1;
	m_RenameBone    = -1;
	m_AnimationPanel.ResetTestPose();
}

void ModelEditor::ClampSelection()
{
	const int boneCount = static_cast<int>( m_Model.GetSource().GetBoneCount() );
	std::erase_if( m_OtherSelectedBones, [boneCount]( int bone ) { return bone >= boneCount; } );
	std::erase_if( m_OtherElements, [boneCount]( const auto& entry ) { return entry.first >= boneCount; } );
	if( m_SelectedBone >= boneCount )
	{
		SelectBone( -1 );
		m_SelectedSubMesh = -1;
		SetActiveElements( {} );
	}

	const MeshData* drawMesh = GetDrawMesh( m_SelectedBone );
	if( m_SelectedSubMesh >= ( drawMesh != nullptr ? static_cast<int>( drawMesh->subMeshes.size() ) : 0 ) )
	{
		m_SelectedSubMesh = -1;
	}

	// Note: In every mesh, an edit that keeps the vertices and faces in place also keeps the selection
	ForEachEditedMesh( false, [this] {
		const PolygonMesh* geometry = GetSelectedGeometry();
		if( geometry == nullptr )
		{
			ClearElementSelection();
			return;
		}

		const u32 positionCount = static_cast<u32>( geometry->positions.size() );
		const u32 polygonCount  = static_cast<u32>( geometry->polygons.size() );
		std::erase_if( m_SelectedVertices, [positionCount]( u32 position ) { return position >= positionCount; } );
		std::erase_if( m_SelectedEdges, [positionCount]( const PolygonEdge& edge ) { return edge.b >= positionCount; } );
		std::erase_if( m_SelectedFaces, [polygonCount]( u32 polygon ) { return polygon >= polygonCount; } );
	} );
	PickActiveElementMesh();
}

void ModelEditor::ClearElementSelection()
{
	m_SelectedVertices.clear();
	m_SelectedEdges.clear();
	m_SelectedFaces.clear();
	m_OtherElements.clear();
}

bool ModelEditor::HasElementSelection() const
{
	return !m_SelectedVertices.empty() || !m_SelectedEdges.empty() || !m_SelectedFaces.empty() || !m_OtherElements.empty();
}

ModelEditor::ElementSelection ModelEditor::TakeActiveElements()
{
	const ElementSelection elements{ m_SelectedVertices, m_SelectedEdges, m_SelectedFaces };
	m_SelectedVertices.clear();
	m_SelectedEdges.clear();
	m_SelectedFaces.clear();
	return elements;
}

void ModelEditor::SetActiveElements( ElementSelection elements )
{
	m_SelectedVertices = std::move( elements.vertices );
	m_SelectedEdges    = std::move( elements.edges );
	m_SelectedFaces    = std::move( elements.faces );
}

void ModelEditor::ActivateElementMesh( int bone )
{
	if( bone == m_SelectedBone )
		return;

	ElementSelection active = TakeActiveElements();
	if( m_SelectedBone >= 0 && !active.IsEmpty() )
	{
		m_OtherElements[m_SelectedBone] = std::move( active );
	}

	const auto elementsIt = m_OtherElements.find( bone );
	if( elementsIt != m_OtherElements.end() )
	{
		SetActiveElements( std::move( elementsIt->second ) );
		m_OtherElements.erase( elementsIt );
	}
	m_SelectedBone    = bone;
	m_SelectedSubMesh = -1;
	m_OtherSelectedBones.clear();
}

bool ModelEditor::HasElementsIn( int bone ) const
{
	const bool bActive = !m_SelectedVertices.empty() || !m_SelectedEdges.empty() || !m_SelectedFaces.empty();
	return bone == m_SelectedBone ? bActive : m_OtherElements.contains( bone );
}

void ModelEditor::SelectWholeMesh( int bone, RowClick click )
{
	// Note: In Edit mode the row of a mesh selects all of it, as vertices, edges or faces
	if( click == RowClick::Replace )
	{
		ClearElementSelection();
	}
	const bool bHad = HasElementsIn( bone );
	ActivateElementMesh( bone );
	if( click == RowClick::Toggle && bHad )
	{
		SetActiveElements( {} );
		PickActiveElementMesh();
		return;
	}
	SelectAllInMesh();
}

void ModelEditor::PickActiveElementMesh()
{
	const bool bActiveEmpty = m_SelectedVertices.empty() && m_SelectedEdges.empty() && m_SelectedFaces.empty();
	if( bActiveEmpty && !m_OtherElements.empty() )
	{
		ActivateElementMesh( m_OtherElements.begin()->first );
	}
}

void ModelEditor::ForEachEditedMesh( bool bAllShown, const std::function<void()>& fn )
{
	const int                       activeBone    = m_SelectedBone;
	int                             activeSubMesh = m_SelectedSubMesh;
	std::map<int, ElementSelection> elements      = std::move( m_OtherElements );
	elements[activeBone]                          = TakeActiveElements();
	m_OtherElements.clear();

	std::vector<int> bones;
	if( bAllShown )
	{
		const EditableModelSource& source = m_Model.GetSource();
		for( u64 meshIndex = 0; meshIndex < source.meshes.size(); ++meshIndex )
		{
			const int bone = static_cast<int>( source.meshes[meshIndex].bone );
			if( !source.meshStates[meshIndex].bHidden && bone != activeBone )
			{
				bones.push_back( bone );
			}
		}
	}
	else
	{
		for( const auto& [bone, selection] : elements )
		{
			if( bone != activeBone )
			{
				bones.push_back( bone );
			}
		}
	}
	const bool bActiveShown = m_Model.GetBoneMesh( activeBone ) >= 0 && !IsMeshHidden( activeBone );
	if( activeBone >= 0 && ( !bAllShown || bActiveShown ) )
	{
		bones.push_back( activeBone );
	}

	for( const int bone : bones )
	{
		m_SelectedBone    = bone;
		m_SelectedSubMesh = bone == activeBone ? activeSubMesh : -1;
		SetActiveElements( std::move( elements[bone] ) );
		fn();
		elements[bone] = TakeActiveElements();
		if( bone == activeBone )
		{
			activeSubMesh = m_SelectedSubMesh;
		}
	}

	m_SelectedBone    = activeBone;
	m_SelectedSubMesh = activeSubMesh;
	SetActiveElements( std::move( elements[activeBone] ) );
	for( auto& [bone, selection] : elements )
	{
		if( bone != activeBone && !selection.IsEmpty() )
		{
			m_OtherElements[bone] = std::move( selection );
		}
	}
}

void ModelEditor::ApplyToEachMesh( const std::function<void()>& edit )
{
	m_Model.BeginGroup();
	ForEachEditedMesh( false, edit );
	m_Model.EndGroup();
}

std::vector<std::pair<int, ModelEditor::ElementSelection>> ModelEditor::GetElementMeshes() const
{
	std::vector<std::pair<int, ElementSelection>> meshes( m_OtherElements.begin(), m_OtherElements.end() );
	ElementSelection                              active{ m_SelectedVertices, m_SelectedEdges, m_SelectedFaces };
	if( m_SelectedBone >= 0 && !active.IsEmpty() )
	{
		meshes.emplace_back( m_SelectedBone, std::move( active ) );
	}
	return meshes;
}

std::vector<u32> ModelEditor::GetElementPositions( int bone, const ElementSelection& elements ) const
{
	const PolygonMesh* geometry = m_Model.GetBoneGeometry( bone );
	if( geometry == nullptr )
		return {};

	std::vector<u32> positions = elements.vertices;
	for( const PolygonEdge& edge : elements.edges )
	{
		positions.insert( positions.end(), { edge.a, edge.b } );
	}
	for( const u32 face : elements.faces )
	{
		const std::vector<u32> facePositions = ModelSelection::GetPolygonPositions( *geometry, face );
		positions.insert( positions.end(), facePositions.begin(), facePositions.end() );
	}
	SortUnique( positions );
	return positions;
}

u64 ModelEditor::CountSelectedPositions() const
{
	if( m_OtherElements.empty() )
		return GetSelectedPositions().size();

	u64 count = 0;
	for( const auto& [bone, elements] : GetElementMeshes() )
	{
		count += GetElementPositions( bone, elements ).size();
	}
	return count;
}

void ModelEditor::SelectAllInMesh()
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	if( geometry == nullptr )
		return;

	// Note: The selected elements of the other meshes don't change
	SetActiveElements( {} );
	switch( m_SelectionMode )
	{
	case SelectionMode::Vertex:
		m_SelectedVertices = ModelSelection::GetMeshPositions( *geometry, -1 );
		std::sort( m_SelectedVertices.begin(), m_SelectedVertices.end() );
		break;
	case SelectionMode::Edge:
		CombineSelected( m_SelectedEdges, ModelOperations::GetEdges( *geometry ), 0 );
		break;
	case SelectionMode::Face:
		m_SelectedFaces = ModelSelection::GetMeshPolygons( *geometry, -1 );
		break;
	default:
		m_SelectedSubMesh = -1;
		break;
	}
}

void ModelEditor::SetSelectionMode( SelectionMode mode )
{
	SetEditorMode( EditorMode::Edit );
	m_SelectionMode = mode;
	ClearElementSelection();
}

void ModelEditor::SetEditorMode( EditorMode mode )
{
	// Note: Edit mode edits every mesh that is shown, and the selected mesh is the active one
	m_Model.EndLiveEdit();
	m_EditorMode = mode;
	ClearElementSelection();
	if( mode == EditorMode::Edit )
	{
		m_OtherSelectedBones.clear();
	}
}

bool ModelEditor::MovesSelectedBone() const
{
	return m_SelectedBone >= 0 && ( m_EditorMode == EditorMode::Object || GetSelectedGeometry() == nullptr );
}

void ModelEditor::SelectOnly( int bone, int subMeshIndex )
{
	SelectBone( bone );
	m_SelectedSubMesh = subMeshIndex;
	ClearElementSelection();
}

void ModelEditor::SelectBone( int bone )
{
	m_SelectedBone = bone;
	m_OtherSelectedBones.clear();
}

void ModelEditor::ToggleBone( int bone )
{
	// Note: A bone that is added to the selection becomes the active one, like in Blender
	if( bone == m_SelectedBone )
	{
		m_SelectedBone = m_OtherSelectedBones.empty() ? -1 : m_OtherSelectedBones.back();
		if( !m_OtherSelectedBones.empty() )
		{
			m_OtherSelectedBones.pop_back();
		}
		return;
	}

	if( std::erase( m_OtherSelectedBones, bone ) > 0 )
		return;

	if( m_SelectedBone >= 0 )
	{
		m_OtherSelectedBones.push_back( m_SelectedBone );
	}
	m_SelectedBone = bone;
}

bool ModelEditor::IsBoneSelected( int bone ) const
{
	return bone >= 0 && ( bone == m_SelectedBone || Contains( m_OtherSelectedBones, bone ) );
}

std::vector<u32> ModelEditor::GetMovedBones() const
{
	const ModelSource& source = m_Model.GetSource();
	std::vector<int>   selected( m_OtherSelectedBones );
	selected.insert( selected.begin(), m_SelectedBone );

	std::vector<u32> moved;
	for( const int bone : selected )
	{
		// Note: The limit of steps stops a broken loop of parents
		bool bUnderSelected = false;
		u64  steps          = 0;
		for( u32 parent = source.skeleton.bones[bone].parent; parent < source.GetBoneCount() && steps++ <= source.GetBoneCount() && !bUnderSelected; parent = source.skeleton.bones[parent].parent )
		{
			bUnderSelected = IsBoneSelected( static_cast<int>( parent ) );
		}
		if( !bUnderSelected )
		{
			moved.push_back( static_cast<u32>( bone ) );
		}
	}
	return moved;
}

std::vector<ModelEditor::BoneSegment> ModelEditor::GetBoneSegments() const
{
	// Note: A joint has a length when it isn't at the same place as its parent joint. Other bones, like a group or a root, are only a place
	const ModelSource&       source = m_Model.GetSource();
	const u32                count  = static_cast<u32>( source.GetBoneCount() );
	auto                     joint  = [&]( u32 bone ) { return Vec3( m_AnimationPanel.GetPosedObjectMatrix( bone ).col[3] ); };
	std::vector<BoneSegment> segments;
	for( u32 bone = 0; bone < count; ++bone )
	{
		if( !source.bones[bone].bJoint )
			continue;

		const u32  parent = source.skeleton.bones[bone].parent;
		const Vec3 place  = joint( bone );
		segments.push_back( { bone, parent < count && source.bones[parent].bJoint ? joint( parent ) : place, place } );
	}
	return segments;
}

int ModelEditor::FindBoneAt( Vec2 pixel ) const
{
	if( !m_bDrawSkeleton )
		return -1;

	// Note: The reach is in pixels on a display at 100%
	// Note: Looks for joints first, as several bones meet there, and then for the line from each parent
	const ScreenProjection         projection = GetModelProjection( GetMatrix44FromScaledTransform( GetPendingTransform() ) );
	const float                    reach      = 8.0f * GetDisplayScale();
	const std::vector<BoneSegment> segments   = GetBoneSegments();
	for( const bool bJoints : { true, false } )
	{
		int   nearest = -1;
		float best    = reach * reach;
		for( const BoneSegment& segment : segments )
		{
			Vec2 from;
			Vec2 to;
			if( !projection.Project( bJoints ? segment.to : segment.from, from ) || !projection.Project( segment.to, to ) )
				continue;

			const float distance = GetDistanceToSegmentSq( pixel, from, to );
			if( distance <= best )
			{
				best    = distance;
				nearest = static_cast<int>( segment.bone );
			}
		}
		if( nearest >= 0 )
			return nearest;
	}
	return -1;
}

ScreenProjection ModelEditor::GetModelProjection( const Matrix44& matrix ) const
{
	ScreenProjection    projection;
	const RenderCamera* camera = App::GetRenderer().GetCamera();
	projection.size            = App::GetRenderer().GetRenderTarget().GetSize();
	if( camera != nullptr )
	{
		projection.modelView           = camera->GetViewMatrix() * matrix;
		projection.modelViewProjection = camera->GetProjectionMatrix( projection.size ) * projection.modelView;
	}
	return projection;
}

ScreenProjection ModelEditor::GetScreenProjection() const
{
	return GetModelProjection( GetSelectedBoneMatrix() );
}

void ModelEditor::OnViewportPicked( const PickResult& result, Vec2 pixel )
{
	// Note: Ctrl adds what was clicked to the selection, or removes it when it was selected, like in Windows
	const bool bToggle = ImGui::GetIO().KeyCtrl;
	m_BoneNameIndex    = -1;

	constexpr float kCornerReach = 8.0f;
	const Matrix44  pending      = GetMatrix44FromScaledTransform( GetPendingTransform() );
	if( m_ColliderPanel.Pick( GetModelProjection( pending ), pixel, kCornerReach * GetDisplayScale(), GetSurfacePoint( result, pixel ) ) )
		return;

	// Note: Bones are tested first, as they are drawn over the model
	const int pickedBone = m_EditorMode == EditorMode::Object ? FindBoneAt( pixel ) : -1;
	if( pickedBone >= 0 )
	{
		bToggle ? ToggleBone( pickedBone ) : SelectBone( pickedBone );
		m_SelectedSubMesh  = -1;
		m_bRevealSelection = true;
		return;
	}

	// Note: A click on the ground or on the sky clears the selection, except with Ctrl. In Edit mode the mesh stays selected
	const Entity*                modelEntity = FindPreviewEntity( m_ModelId );
	const PreviewModelComponent* preview     = modelEntity != nullptr ? modelEntity->GetComponent<PreviewModelComponent>() : nullptr;
	const ModelSource::Lookups&  lookups     = m_Model.GetLookups();
	if( preview == nullptr || result.renderable != static_cast<const Renderable*>( preview ) || result.triangle >= lookups.triangleToPolygon.size() )
	{
		if( !bToggle )
		{
			ClearElementSelection();
			m_SelectedSubMesh = -1;
			if( m_EditorMode == EditorMode::Object )
			{
				SelectBone( -1 );
			}
		}
		return;
	}

	const int bone     = static_cast<int>( m_Model.GetSource().meshes[lookups.triangleToMesh[result.triangle]].bone );
	m_bRevealSelection = true;
	if( m_EditorMode == EditorMode::Object )
	{
		bToggle ? ToggleBone( bone ) : SelectBone( bone );
		m_SelectedSubMesh = -1;
		return;
	}

	// Note: The clicked mesh becomes the active one, as Edit mode edits every mesh that is shown. Ctrl keeps the elements of the other meshes
	if( !bToggle )
	{
		ClearElementSelection();
	}
	ActivateElementMesh( bone );

	// Note: The vertex and the edge are looked for in the space of the bone
	const PolygonMesh& mesh    = *GetSelectedGeometry();
	const u32          polygon = lookups.triangleToPolygon[result.triangle];
	m_SelectedSubMesh          = static_cast<int>( ModelSelection::GetSubMeshIndex( mesh, polygon ) );
	switch( m_SelectionMode )
	{
	case SelectionMode::Vertex:
	{
		const u32 vertex = ModelSelection::FindNearestVertex( mesh, polygon, GetScreenProjection(), pixel );
		if( vertex != PolygonVertex::kNoIndex )
		{
			ToggleSelected( m_SelectedVertices, vertex, bToggle );
		}
		break;
	}
	case SelectionMode::Edge:
	{
		PolygonEdge edge;
		if( ModelSelection::FindNearestEdge( mesh, polygon, GetScreenProjection(), pixel, edge ) )
		{
			ToggleSelected( m_SelectedEdges, edge, bToggle );
		}
		break;
	}
	case SelectionMode::Face:
		ToggleSelected( m_SelectedFaces, polygon, bToggle );
		break;
	default:
		ClearElementSelection();
		break;
	}
}

DepthMap ModelEditor::BuildViewDepthMap( const BoundingBox2D& area ) const
{
	// Note: The triangles of hidden meshes are reduced to a point, so they hide nothing and the indices of the others don't change
	const ModelDrawData&        data    = m_Model.GetDrawData();
	const ModelSource::Lookups& lookups = m_Model.GetLookups();
	const EditableModelSource&  source  = m_Model.GetSource();
	std::vector<u32>            indices = data.indices;
	for( u64 triangle = 0; triangle < lookups.triangleToMesh.size() && triangle * 3 + 2 < indices.size(); ++triangle )
	{
		if( source.meshStates[lookups.triangleToMesh[triangle]].bHidden )
		{
			indices[triangle * 3 + 1] = indices[triangle * 3];
			indices[triangle * 3 + 2] = indices[triangle * 3];
		}
	}

	DepthMap depthMap;
	depthMap.Build( data.positions, indices, GetModelProjection( GetMatrix44FromScaledTransform( GetPendingTransform() ) ), area );
	return depthMap;
}

bool ModelEditor::IsMeshHidden( int bone ) const
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	return meshIndex >= 0 && m_Model.GetSource().meshStates[meshIndex].bHidden;
}

void ModelEditor::SetMeshHidden( int bone, bool bHidden )
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	if( meshIndex < 0 )
		return;

	m_Model.SetMeshHidden( static_cast<u32>( meshIndex ), bHidden );
	if( !bHidden )
		return;

	m_OtherElements.erase( bone );
	if( !IsBoneSelected( bone ) )
		return;

	// Note: A mesh that is hidden can't stay selected
	if( bone == m_SelectedBone )
	{
		SetActiveElements( {} );
		m_SelectedSubMesh = -1;
	}
	ToggleBone( bone );
	PickActiveElementMesh();
}

std::vector<u32> ModelEditor::FindSeenPolygons( const DepthMap& depthMap ) const
{
	// Note: Selects each face of the edited mesh that can be seen in some pixel of the rectangle
	const ModelSource::Lookups& lookups   = m_Model.GetLookups();
	const int                   meshIndex = m_Model.GetBoneMesh( m_SelectedBone );
	std::vector<u32>            polygons;
	for( const u32 triangle : depthMap.GetSeenTriangles() )
	{
		if( triangle < lookups.triangleToPolygon.size() && static_cast<int>( lookups.triangleToMesh[triangle] ) == meshIndex )
		{
			polygons.push_back( lookups.triangleToPolygon[triangle] );
		}
	}
	SortUnique( polygons );
	return polygons;
}

void ModelEditor::OnViewportBoxSelected( Vec2 from, Vec2 to )
{
	// Note: Ctrl adds to the selection, like in Windows. A point within a thousandth of the model's size counts as on the surface
	const ImGuiIO& io = ImGui::GetIO();
	BoundingBox2D  area;
	area.Add( from );
	area.Add( to );
	const float     tolerance = Max( GetShownBoundingVolume().GetRadius(), eps_6 ) * 1e-3f;
	const DepthMap  depthMap  = m_bSelectThrough ? DepthMap() : BuildViewDepthMap( area );
	const DepthMap* seen      = m_bSelectThrough ? nullptr : &depthMap;
	const int       how       = io.KeyCtrl ? 1 : 0;

	const EditableModelSource& source = m_Model.GetSource();
	if( m_EditorMode == EditorMode::Edit )
	{
		// Note: Goes over every mesh that is shown, each in the space of its bone
		ForEachEditedMesh( true, [&] {
			const PolygonMesh* geometry = GetSelectedGeometry();
			if( geometry == nullptr )
				return;

			const ScreenProjection projection = GetScreenProjection();
			switch( m_SelectionMode )
			{
			case SelectionMode::Vertex:
				CombineSelected( m_SelectedVertices, ModelSelection::FindPositionsInRect( *geometry, projection, area, seen, tolerance ), how );
				break;
			case SelectionMode::Edge:
				CombineSelected( m_SelectedEdges, ModelSelection::FindEdgesInRect( *geometry, projection, area, seen, tolerance ), how );
				break;
			case SelectionMode::Face:
				CombineSelected( m_SelectedFaces, m_bSelectThrough ? ModelSelection::FindPolygonsInRect( *geometry, projection, area ) : FindSeenPolygons( depthMap ), how );
				break;
			default:
				break;
			}
		} );
		PickActiveElementMesh();
		return;
	}

	// Note: Selects the meshes with a face in the rectangle, which has to be seen unless Through is on, like the faces of Edit mode. Also the
	// bones that are drawn and have their joint in it
	const Matrix44              pending = GetMatrix44FromScaledTransform( GetPendingTransform() );
	const ModelSource::Lookups& lookups = m_Model.GetLookups();
	std::vector<bool>           bTouched( source.meshes.size(), false );
	for( const u32 triangle : m_bSelectThrough ? std::vector<u32>() : depthMap.GetSeenTriangles() )
	{
		if( triangle < lookups.triangleToMesh.size() )
		{
			bTouched[lookups.triangleToMesh[triangle]] = true;
		}
	}
	std::vector<int> found;
	for( u32 meshIndex = 0; meshIndex < source.meshes.size(); ++meshIndex )
	{
		const bool bThrough = m_bSelectThrough && !ModelSelection::FindPolygonsInRect( source.meshes[meshIndex].geometry, GetModelProjection( pending * source.GetMeshMatrix( meshIndex ) ), area ).empty();
		if( !source.meshStates[meshIndex].bHidden && ( bTouched[meshIndex] || bThrough ) )
		{
			found.push_back( static_cast<int>( source.meshes[meshIndex].bone ) );
		}
	}
	if( m_bDrawSkeleton )
	{
		const ScreenProjection projection = GetModelProjection( pending );
		for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
		{
			Vec2 pixel;
			if( source.bones[bone].bJoint && projection.Project( Vec3( m_AnimationPanel.GetPosedObjectMatrix( bone ).col[3] ), pixel ) && area.Contains( pixel ) )
			{
				found.push_back( static_cast<int>( bone ) );
			}
		}
	}

	std::vector<int> selected( m_OtherSelectedBones );
	if( m_SelectedBone >= 0 )
	{
		selected.push_back( m_SelectedBone );
	}
	std::sort( selected.begin(), selected.end() );
	CombineSelected( selected, found, how );

	// Note: The active bone doesn't change while it is still selected
	int active = m_SelectedBone;
	if( active < 0 || !Contains( selected, active ) )
	{
		active = selected.empty() ? -1 : selected.front();
	}
	SelectBone( active );
	for( const int bone : selected )
	{
		if( bone != active )
		{
			m_OtherSelectedBones.push_back( bone );
		}
	}
	m_SelectedSubMesh = -1;
}

void ModelEditor::SelectAll()
{
	const ModelSource& source = m_Model.GetSource();
	if( m_EditorMode == EditorMode::Edit )
	{
		// Note: Goes over every mesh that is shown
		ForEachEditedMesh( true, [this] { SelectAllInMesh(); } );
		PickActiveElementMesh();
		return;
	}

	// Note: Selects every mesh, and also every bone while they are drawn
	for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
	{
		const bool bShown = ( m_Model.GetBoneMesh( static_cast<int>( bone ) ) >= 0 && !IsMeshHidden( static_cast<int>( bone ) ) ) || ( source.bones[bone].bJoint && m_bDrawSkeleton );
		if( bShown && !IsBoneSelected( static_cast<int>( bone ) ) )
		{
			ToggleBone( static_cast<int>( bone ) );
		}
	}
}

void ModelEditor::ClearSelection()
{
	if( m_EditorMode == EditorMode::Edit && HasElementSelection() )
	{
		ClearElementSelection();
		return;
	}
	ClearElementSelection();
	SelectBone( -1 );
	m_SelectedSubMesh = -1;
}

void ModelEditor::DrawMenus()
{
	if( ImGui::BeginMenu( "File" ) )
	{
		if( ImGui::MenuItem( "New" ) )
		{
			NewModel();
		}

		const ResourceManager& resources = App::GetSession().GetResourceManager();
		std::string            picked;
		if( ImGui::BeginMenu( "Load", !resources.GetResourceNames<GModel>().empty() ) )
		{
			picked = DrawFileItems<GModel>();
			ImGui::EndMenu();
		}
		ShowTooltip( "Opens a .gmodel of any assets folder, the Model Editor's own, like a Blender .blend" );

		if( ImGui::MenuItem( "Save", "Ctrl+S", false, !m_Model.IsEmpty() ) )
		{
			if( m_Model.GetSourcePath().empty() )
			{
				m_NameRequest = NameAction::SaveAs;
			}
			else
			{
				m_Model.Save();
			}
		}
		ShowTooltip( "Writes the model to its .gmodel, whole: what FBX keeps, its materials as they are, its material libraries, which meshes are hidden and the primitives' sizes. The .skel and .clips are written too when they changed. A model not saved yet asks for a name" );

		if( ImGui::MenuItem( "Save As...", nullptr, false, !m_Model.IsEmpty() ) )
		{
			m_NameRequest = NameAction::SaveAs;
		}
		ShowTooltip( "Saves the model as a .gmodel in an assets folder, next to its other files. A new model gets a folder with its name" );

		ImGui::Separator();
		if( ImGui::BeginMenu( "Import", !resources.GetResourceNames<Model>().empty() ) )
		{
			picked = DrawFileItems<Model>();
			ImGui::EndMenu();
		}
		ShowTooltip( "Opens an .obj or .fbx of any assets folder as a new model, saved as a .gmodel of its own" );

		if( ImGui::MenuItem( "Export...", nullptr, false, !m_Model.IsEmpty() ) )
		{
			m_NameRequest = NameAction::Export;
		}
		ShowTooltip( "Writes the model into an assets folder, next to its other files, as an .obj or .fbx by the name's extension, .fbx without one. An OBJ's materials stay in their .mtl files. An FBX is written whole, with its bones, skins and materials, its pivots and pre-rotations baked into plain transforms. The .skel and .clips are written too when they changed" );

		ImGui::EndMenu();
		if( !picked.empty() )
		{
			OpenFile( picked );
		}
	}

	if( ImGui::BeginMenu( "Edit" ) )
	{
		const std::string undoLabel = m_Model.CanUndo() ? "Undo " + m_Model.GetUndoLabel() : std::string( "Undo" );
		if( ImGui::MenuItem( undoLabel.c_str(), "Ctrl+Z", false, m_Model.CanUndo() ) )
		{
			Undo();
		}

		const std::string redoLabel = m_Model.CanRedo() ? "Redo " + m_Model.GetRedoLabel() : std::string( "Redo" );
		if( ImGui::MenuItem( redoLabel.c_str(), "Ctrl+Y", false, m_Model.CanRedo() ) )
		{
			Redo();
		}

		ImGui::EndMenu();
	}

	if( ImGui::BeginMenu( "Add" ) )
	{
		DrawAddMenuItems( Vec3::V_Zero );
		ImGui::EndMenu();
	}

	if( ImGui::BeginMenu( "View" ) )
	{
		if( ImGui::MenuItem( "Frame Model", "F", false, !m_Model.IsEmpty() ) )
		{
			FrameModel();
		}

		if( ImGui::MenuItem( "Frame on Open", nullptr, m_bFrameOnOpen ) )
		{
			m_bFrameOnOpen = !m_bFrameOnOpen;
		}
		ShowTooltip( "Points the camera at the whole model each time one is opened or imported. Off keeps the camera where it is, for reopening a model and comparing" );

		ImGui::Separator();

		if( ImGui::MenuItem( "Ground", nullptr, m_bShowGround ) )
		{
			m_bShowGround = !m_bShowGround;
			PlaceSunAndGround();
		}

		if( ImGui::MenuItem( "Grid", nullptr, m_bShowGrid ) )
		{
			m_bShowGrid = !m_bShowGrid;
		}
		ShowTooltip( "Lines on the floor around the origin, every tenth brighter, X and Z in their colors" );

		if( ImGui::MenuItem( "Bounding Volume", nullptr, m_bShowBoundingVolume ) )
		{
			m_bShowBoundingVolume = !m_bShowBoundingVolume;
		}

		if( ImGui::MenuItem( "Debug Draw Mesh", nullptr, m_bDebugDrawMesh ) )
		{
			m_bDebugDrawMesh = !m_bDebugDrawMesh;
		}
		ShowTooltip( "Draws the selected mesh's faces and edges see-through in a light color, over the model, so its shape shows from any side. The selection stays blue on top" );

		if( ImGui::MenuItem( "Wireframe in Edit Mode", nullptr, m_bShowWireframe ) )
		{
			m_bShowWireframe = !m_bShowWireframe;
		}
		ShowTooltip( "Draws the selected mesh's polygon sides over its lit surface in Edit mode, and its corners in Vertex mode, so what a click picks shows. Hidden behind the model, unlike Debug Draw Mesh" );

		if( ImGui::MenuItem( "Normals", nullptr, m_bShowNormals ) )
		{
			m_bShowNormals = !m_bShowNormals;
		}
		ShowTooltip( "Draws each vertex normal as a short line, of the selection or of the whole model" );

		ImGui::BeginDisabled( !m_bShowNormals );
		ImGui::PushItemWidth( 120.0f * GetDisplayScale() );
		Inspector::PropertyLabel( "Normal length" );
		ImGui::SliderFloat( "##NormalLength", &m_NormalLength, 0.001f, 0.1f, "%.3f", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp );
		ImGui::PopItemWidth();
		ShowTooltip( "How long the normal lines are, as a share of the model's size" );
		ImGui::EndDisabled();

		ImGui::EndMenu();
	}

	// Note: The Gizmo menu is left out, as its options are buttons over the Viewport
	DrawSettingsMenu();
	DrawHelpMenu();
}

bool ModelEditor::DrawViewportOverlay( Vec2 position, Vec2 size )
{
	// Note: The background is see-through, so the model can be seen behind the buttons
	const float margin = 8.0f * GetDisplayScale();
	ImGui::SetCursorScreenPos( ImVec2( position.x + margin, position.y + margin ) );

	PushToolbarStyle( GetDisplayScale() );

	bool bOver = GetGizmo().DrawButtons( true );

	// Note: The buttons for what a click selects: the parts of a mesh in Edit mode, and whole meshes in Object mode
	struct SelectionButton
	{
		SelectionMode mode;
		EditorIcon    icon;
		const char*   tooltip;
	};
	constexpr SelectionButton kSelectionButtons[kSelectionModeCount] = {
	    { SelectionMode::Vertex, EditorIcon::Vertex, "Edit mode: select vertices (1)" },
	    { SelectionMode::Edge, EditorIcon::Edge, "Edit mode: select edges (2)" },
	    { SelectionMode::Face, EditorIcon::Face, "Edit mode: select faces (3)" },
	    { SelectionMode::SubMesh, EditorIcon::SubMesh, "Edit mode: select sub-meshes (4)" } };

	const float spacing = ImGui::GetStyle().ItemInnerSpacing.x;
	ImGui::SameLine( 0.0f, margin * 2.0f );
	for( const SelectionButton& button : kSelectionButtons )
	{
		if( EditorIcons::Button( button.tooltip, button.icon, button.tooltip, m_EditorMode == EditorMode::Edit && m_SelectionMode == button.mode ) )
		{
			SetSelectionMode( button.mode );
		}
		bOver |= ImGui::IsItemHovered();
		ImGui::SameLine( 0.0f, spacing );
	}
	if( EditorIcons::Button( "Mesh", EditorIcon::Mesh, "Object mode: select and move whole meshes and bones (Tab switches to Edit mode and back)", m_EditorMode == EditorMode::Object ) )
	{
		SetEditorMode( EditorMode::Object );
	}
	bOver |= ImGui::IsItemHovered();
	// Note: Like the X-ray toggle of Blender
	ImGui::SameLine( 0.0f, margin * 2.0f );
	ImGui::PushStyleColor( ImGuiCol_Button, m_bSelectThrough ? kColorAccent : WithAlpha( kColorStrip, 0.85f ) );
	if( ImGui::Button( "Through" ) )
	{
		m_bSelectThrough = !m_bSelectThrough;
	}
	ImGui::PopStyleColor();
	bOver |= ImGui::IsItemHovered();
	ShowTooltip( "A rectangle dragged in the Viewport also selects what is hidden behind the model, like Blender's X-ray. Alt+Z. Ctrl+drag adds to the selection, A selects all and Alt+A nothing" );

	// Note: The view stays the same when the camera mode changes
	ImGui::SameLine( 0.0f, margin );
	const std::string cameraPreview = std::string( "Camera: " ) + ( m_CameraMode == CameraMode::Orbit ? "Orbit" : "Free" );
	const bool        bCameraOpen   = ImGui::BeginCombo( "##Camera", cameraPreview.c_str(), ImGuiComboFlags_WidthFitPreview );
	bOver |= ImGui::IsItemHovered();
	ShowTooltip( "Orbit: right drag turns around the model, middle drag pans, the wheel zooms. Free: hold right and look around, WASD moves, Q and E go down and up, Shift goes faster. Switching keeps the view" );
	if( bCameraOpen )
	{
		if( ImGui::MenuItem( "Orbit", nullptr, m_CameraMode == CameraMode::Orbit ) )
		{
			SetCameraMode( CameraMode::Orbit );
		}
		if( ImGui::MenuItem( "Free", nullptr, m_CameraMode == CameraMode::Free ) )
		{
			SetCameraMode( CameraMode::Free );
		}
		ImGui::EndCombo();
	}

	// Note: Like the name of the view in Blender, "Front Ortho" or "User Persp"
	ImGui::SameLine( 0.0f, margin );
	const std::string viewPreview = std::string( ViewPresets::GetName( m_View ) ) + ( IsOrthographic() ? " Ortho" : " Persp" );
	const bool        bViewOpen   = ImGui::BeginCombo( "##View", viewPreview.c_str(), ImGuiComboFlags_WidthFitPreview );
	bOver |= ImGui::IsItemHovered();
	ShowTooltip( "Looks at the model from the front, which is -Z, a side, the top or the bottom, orthographic until the view is turned away, like Blender's numpad views. F1, F2 and F3, with Ctrl for the opposite side, and F4 switches between orthographic and perspective" );
	if( bViewOpen )
	{
		static const char* kShortcuts[kViewPresetCount] = { "", "F1", "Ctrl+F1", "F2", "Ctrl+F2", "F3", "Ctrl+F3" };
		for( int i = 1; i < kViewPresetCount; ++i )
		{
			const ViewPreset view = static_cast<ViewPreset>( i );
			if( ImGui::MenuItem( ViewPresets::GetName( view ), kShortcuts[i], m_View == view ) )
			{
				SetView( view );
			}
		}
		ImGui::Separator();
		if( ImGui::MenuItem( "Orthographic", "F4", IsOrthographic() ) )
		{
			ToggleOrthographic();
		}
		ImGui::EndCombo();
	}

	PopToolbarStyle();
	return bOver;
}

void ModelEditor::DrawPanels()
{
	UpdateView();
	UpdateAnimation();
	DrawModelPanel();
	DrawInspector();
	DrawAssetPanel();
	DrawColliderPanel();
	DrawStatistics();
	DrawNamePopup();
	DrawContextMenu();
	DrawShortcuts();
	DrawRenamePopup();
	DrawLockedSkeletonPopup();
	DrawEditingPanels();
	DrawDebugShapes();

	// Note: A drag ends as one undo step when the gizmo, or a field of Transform, is released
	if( m_bPoseDragging && !GetGizmo().IsInUse() && !ImGui::IsAnyItemActive() )
	{
		m_bPoseDragging = false;
	}
	if( m_Model.IsLiveEditing() && !GetGizmo().IsInUse() && !ImGui::IsAnyItemActive() )
	{
		m_Model.EndLiveEdit();
	}

	// Note: The shortcuts don't work while the user types in a text field
	if( ImGui::GetIO().WantTextInput )
		return;

	if( ImGui::IsKeyPressed( ImGuiKey_F, false ) && !m_Model.IsEmpty() )
	{
		FrameModel();
	}

	if( ImGui::IsKeyChordPressed( ImGuiMod_Ctrl | ImGuiKey_Z ) )
	{
		Undo();
	}

	if( ImGui::IsKeyChordPressed( ImGuiMod_Ctrl | ImGuiKey_S ) && !m_Model.IsEmpty() )
	{
		if( m_Model.GetSourcePath().empty() )
		{
			m_NameRequest = NameAction::SaveAs;
		}
		else
		{
			m_Model.Save();
		}
	}

	if( ImGui::IsKeyChordPressed( ImGuiMod_Ctrl | ImGuiKey_Y ) || ImGui::IsKeyChordPressed( ImGuiMod_Ctrl | ImGuiMod_Shift | ImGuiKey_Z ) )
	{
		Redo();
	}

	// Note: F1 to F3 are the views of Blender's numpad, for keyboards without one. Ctrl gives the opposite side
	const ImGuiKey   viewKeys[3] = { ImGuiKey_F1, ImGuiKey_F2, ImGuiKey_F3 };
	const ViewPreset views[3][2] = { { ViewPreset::Front, ViewPreset::Back }, { ViewPreset::Right, ViewPreset::Left }, { ViewPreset::Top, ViewPreset::Bottom } };
	for( int i = 0; i < 3; ++i )
	{
		if( ImGui::IsKeyChordPressed( viewKeys[i] ) )
		{
			SetView( views[i][0] );
		}
		if( ImGui::IsKeyChordPressed( ImGuiMod_Ctrl | viewKeys[i] ) )
		{
			SetView( views[i][1] );
		}
	}
	if( ImGui::IsKeyChordPressed( ImGuiKey_F4 ) )
	{
		ToggleOrthographic();
	}

	// Note: The letters don't work while a mouse button moves the camera, which also uses them. The right click menu has the other actions
	const bool bCameraHeld = Input::IsMouseButtonDown( eInputMouseButtons::RIGHT ) || Input::IsMouseButtonDown( eInputMouseButtons::MIDDLE );
	if( bCameraHeld )
		return;

	// Note: The same keys as Unity: Q, W, E and R
	const std::pair<ImGuiKey, GizmoMode> gizmoKeys[] = { { ImGuiKey_Q, GizmoMode::Selection }, { ImGuiKey_W, GizmoMode::Translate }, { ImGuiKey_E, GizmoMode::Rotate }, { ImGuiKey_R, GizmoMode::Scale } };
	for( const auto& [key, mode] : gizmoKeys )
	{
		if( ImGui::IsKeyChordPressed( key ) )
		{
			GetGizmo().SetMode( mode );
		}
	}
	if( ImGui::IsKeyChordPressed( ImGuiKey_Delete ) && CanDeleteSelection() )
	{
		DeleteSelection();
	}

	// Note: The same keys as Blender: A, Alt+A and Alt+Z
	if( ImGui::IsKeyChordPressed( ImGuiKey_A ) )
	{
		SelectAll();
	}
	if( ImGui::IsKeyChordPressed( ImGuiMod_Alt | ImGuiKey_A ) )
	{
		ClearSelection();
	}
	if( ImGui::IsKeyChordPressed( ImGuiMod_Alt | ImGuiKey_Z ) )
	{
		m_bSelectThrough = !m_bSelectThrough;
	}

	// Note: Tab changes the mode like in Blender. The keys 1 to 4 also go to Edit mode
	if( ImGui::IsKeyChordPressed( ImGuiKey_Tab ) )
	{
		SetEditorMode( m_EditorMode == EditorMode::Object ? EditorMode::Edit : EditorMode::Object );
	}
	for( int i = 0; i < kSelectionModeCount; ++i )
	{
		if( ImGui::IsKeyChordPressed( static_cast<ImGuiKey>( ImGuiKey_1 + i ) ) )
		{
			SetSelectionMode( static_cast<SelectionMode>( i ) );
		}
	}
}

void ModelEditor::DrawEditingPanels()
{
	const u64 revision = m_Model.GetRevision();
	m_AnimationPanel.Draw( m_SelectedBone );
	m_MaterialPanel.DrawEditPopup( GetDisplayScale() );
	const bool bNewMaterial = m_MaterialPanel.DrawNewPopup();
	if( m_Model.GetRevision() != revision )
	{
		OnModelEdited();
	}
	if( bNewMaterial )
	{
		SelectOnly( m_SelectedBone );
	}
}

void ModelEditor::BuildDockLayout( u32& viewportNode )
{
	ImGuiID modelNode     = 0;
	ImGuiID remainingNode = 0;
	ImGui::DockBuilderSplitNode( viewportNode, ImGuiDir_Left, 0.2f, &modelNode, &remainingNode );

	ImGuiID timelineNode = 0;
	ImGuiID topNode      = 0;
	ImGui::DockBuilderSplitNode( remainingNode, ImGuiDir_Down, 0.28f, &timelineNode, &topNode );
	ImGui::DockBuilderDockWindow( AnimationPanel::kWindow, timelineNode );

	ImGuiID inspectorNode = 0;
	ImGuiID middleNode    = 0;
	ImGui::DockBuilderSplitNode( topNode, ImGuiDir_Right, 0.25f, &inspectorNode, &middleNode );

	const ImGuiStyle&    style            = ImGui::GetStyle();
	const float          statisticsHeight = ImGui::GetFrameHeight() * 2.0f + style.WindowPadding.y * 2.0f + style.ItemSpacing.y;
	const ImGuiDockNode* middle           = ImGui::DockBuilderGetNode( middleNode );
	const float          statisticsShare  = middle != nullptr && middle->Size.y > 0.0f ? Clamp( statisticsHeight / middle->Size.y, 0.02f, 0.5f ) : 0.08f;
	ImGuiID              statisticsNode   = 0;
	ImGuiID              centerNode       = 0;
	ImGui::DockBuilderSplitNode( middleNode, ImGuiDir_Down, statisticsShare, &statisticsNode, &centerNode );

	ImGui::DockBuilderDockWindow( kModelWindow, modelNode );
	ImGui::DockBuilderDockWindow( kAssetWindow, inspectorNode );
	ImGui::DockBuilderDockWindow( ColliderPanel::kWindow, inspectorNode );
	ImGui::DockBuilderDockWindow( kInspectorWindow, inspectorNode );
	ImGui::DockBuilderDockWindow( kStatisticsWindow, statisticsNode );
	viewportNode = centerNode;
}

void ModelEditor::DrawDebugShapes()
{
	const ModelDrawData& data   = m_Model.GetDrawData();
	const Matrix44       matrix = GetMatrix44FromScaledTransform( GetPendingTransform() );

	DrawGrid();
	if( const Entity* camera = FindPreviewEntity( m_CameraId ) )
	{
		m_ColliderPanel.DrawInViewport( matrix, camera->GetPosition() );
	}

	// Note: The boxes are drawn over the model, and the normals behind its surfaces aren't seen
	if( m_bShowBoundingVolume )
	{
		debugDraw::DrawBox( data.GetBoundingVolume(), matrix, ToColor( kColorTextDisabled ), false );
	}

	if( m_SelectedBone >= 0 && m_Model.GetSource().bones[m_SelectedBone].bJoint )
	{
		m_WeightBone = m_SelectedBone;
	}
	if( m_bShowWeights )
	{
		DrawWeights( matrix );
	}

	if( m_bDrawSkeleton )
	{
		DrawSkeleton( matrix );
	}

	// Note: Drawn before the selection, so the selection is on top
	const bool bMeshDebug = m_bDebugDrawMesh && GetSelectedGeometry() != nullptr;
	if( bMeshDebug )
	{
		DrawMeshDebug( GetSelectedBoneMatrix() );
	}

	// Note: In Edit mode, draws what can be picked in every mesh that is shown, and the selected elements. The box of their mesh isn't drawn, as
	// it would hide them
	if( m_EditorMode == EditorMode::Edit )
	{
		ForEachEditedMesh( true, [this, bMeshDebug] {
			if( m_bShowWireframe && !bMeshDebug )
			{
				DrawWireframe( GetSelectedBoneMatrix() );
			}
			if( HasElementSelection() )
			{
				DrawElementHighlight( GetSelectedBoneMatrix() );
			}
		} );
	}
	if( !HasElementSelection() )
	{
		debugDraw::DrawBox( GetSelectionBoundingVolume( data, m_Model.GetBoneMesh( m_SelectedBone ), m_SelectedSubMesh ), matrix, ToColor( kColorAccentBright ), false );
		for( const int bone : m_OtherSelectedBones )
		{
			debugDraw::DrawBox( GetSelectionBoundingVolume( data, m_Model.GetBoneMesh( bone ), -1 ), matrix, ToColor( kColorAccent ), false );
		}
	}

	if( m_bShowNormals )
	{
		DrawNormals( matrix );
	}

	// Note: While the menu is open, shows the face that Add would place a shape on
	if( m_ContextMesh >= 0 )
	{
		DrawContextFace( matrix );
	}
}

void ModelEditor::DrawGrid()
{
	// Note: In perspective, the grid is on the floor around the origin, and only when there is a model. In orthographic views it faces the camera
	const OrbitCameraComponent* orbit         = GetOrbitCamera();
	const bool                  bOrthographic = orbit != nullptr && orbit->IsOrthographic();
	if( !m_bShowGrid || ( !bOrthographic && m_Model.IsEmpty() ) )
		return;

	// Note: The two axes of the grid. They are X and Z, like the floor, unless the view looks along one of them
	int axes[2] = { 0, 2 };
	if( m_View == ViewPreset::Front || m_View == ViewPreset::Back )
	{
		axes[1] = 1;
	}
	else if( m_View == ViewPreset::Right || m_View == ViewPreset::Left )
	{
		axes[0] = 2;
		axes[1] = 1;
	}

	// Note: The step is a power of ten that gives 10 to 100 lines. Every tenth line is brighter, and the axes have their own colors
	const BoundingBox shown         = GetShownBoundingVolume();
	const float       shownExtent   = shown.IsEmpty() ? 1.0f : shown.GetRadius() * 4.0f;
	const float       extent        = bOrthographic ? orbit->GetViewHalfWidth() * 1.5f : Max( m_OrbitDistance, shownExtent );
	const float       step          = GetGridStep( extent * 2.0f, 10.0f );
	const Vec3        target        = bOrthographic ? orbit->GetTarget() : Vec3::V_Zero;
	const Color       minor         = Color::V_Gray.WithAlpha( 0.25f );
	const Color       major         = Color::V_Gray.WithAlpha( 0.6f );
	const Color       axisColors[3] = { ToColor( kColorAxisX ), ToColor( kColorAxisY ), ToColor( kColorAxisZ ) };
	for( int side = 0; side < 2; ++side )
	{
		// Note: Each line has a fixed value on this axis, and goes along the other one
		const int   fixed  = axes[side];
		const int   runs   = axes[1 - side];
		const float center = target[fixed];
		const float middle = target[runs];
		for( i64 n = static_cast<i64>( std::ceil( ( center - extent ) / step ) ); static_cast<float>( n ) * step <= center + extent; ++n )
		{
			// Note: A bit above the floor, so the lines don't flicker with a ground at the origin
			Vec3 from   = bOrthographic ? Vec3::V_Zero : Vec3( 0.0f, extent * 1e-4f, 0.0f );
			from[fixed] = static_cast<float>( n ) * step;
			Vec3 to     = from;
			from[runs]  = middle - extent;
			to[runs]    = middle + extent;

			Color lineColor = n % 10 == 0 ? major : minor;
			if( n == 0 )
			{
				lineColor = axisColors[runs];
			}
			debugDraw::DrawLine( from, to, lineColor );
		}
	}
}

void ModelEditor::DrawBoneShape( const Vec3& from, const Vec3& to, bool bSelected )
{
	// Note: Without the model of a bone, draws a line
	if( !m_bBoneShapeLoaded )
	{
		m_bBoneShapeLoaded = true;

		constexpr const char* kBoneModel = "bone";
		const shared<Model>   model      = App::GetSession().GetResourceManager().FindResource<Model>( kBoneModel );
		ModelSource           shape;
		if( model != nullptr && ObjFile::Import( model->GetPath(), shape ) && !shape.meshes.empty() )
		{
			m_BoneShape      = shape.meshes[0].geometry;
			m_BoneShapeEdges = ModelOperations::GetEdges( m_BoneShape );
		}
	}

	const Color edge   = bSelected ? ToColor( kColorAccentBright ) : Color::V_LightGray;
	const Color fill   = edge.WithAlpha( bSelected ? 0.45f : 0.25f );
	const Vec3  along  = to - from;
	const float length = along.Length();
	if( length < eps_6 )
		return;
	if( m_BoneShape.positions.empty() )
	{
		debugDraw::DrawLine( from, to, edge, false );
		return;
	}

	// Note: The Y of the bone's model goes from joint to joint, scaled by the length of the bone
	const Vec3 y = along * Scalar( 1.0f / length );
	Vec3       x;
	Vec3       z;
	GetPerpendicularAxes( y, x, z );
	const Matrix44 matrix( Vec4( x * Scalar( length ), 0.0f ), Vec4( y * Scalar( length ), 0.0f ), Vec4( z * Scalar( length ), 0.0f ), Vec4( from, 1.0f ) );
	auto           toWorld = [&]( u32 position ) { return TransformPoint( matrix, m_BoneShape.positions[position] ); };

	for( const Polygon& polygon : m_BoneShape.polygons )
	{
		const Vec3 first = toWorld( m_BoneShape.vertices[polygon.firstVertex].position );
		for( u32 i = 1; i + 1 < polygon.vertexCount; ++i )
		{
			debugDraw::DrawTriangle( first, toWorld( m_BoneShape.vertices[polygon.firstVertex + i].position ), toWorld( m_BoneShape.vertices[polygon.firstVertex + i + 1].position ), fill, false );
		}
	}
	for( const PolygonEdge& shapeEdge : m_BoneShapeEdges )
	{
		debugDraw::DrawLine( toWorld( shapeEdge.a ), toWorld( shapeEdge.b ), edge, false );
	}
}

void ModelEditor::DrawSkeleton( const Matrix44& transform )
{
	// Note: Each joint has a small cross, so a root can be seen too. It has the same size on the screen at any distance
	const Entity* camera = FindPreviewEntity( m_CameraId );
	for( const BoneSegment& segment : GetBoneSegments() )
	{
		const bool bSelected = IsBoneSelected( static_cast<int>( segment.bone ) );
		const Vec3 place     = TransformPoint( transform, segment.to );
		DrawBoneShape( TransformPoint( transform, segment.from ), place, bSelected );

		const Color  color = bSelected ? ToColor( kColorAccentBright ) : Color::V_LightGray;
		const Scalar halfSize( ( camera != nullptr ? place.Distance( camera->GetPosition() ) : 1.0f ) * 0.01f );
		for( const Vec3& axis : { Vec3::V_Right, Vec3::V_Up, Vec3::V_Back } )
		{
			debugDraw::DrawLine( place - axis * halfSize, place + axis * halfSize, color, false );
		}
	}
}

void ModelEditor::DrawMeshDebug( const Matrix44& transform )
{
	const PolygonMesh& mesh = *GetSelectedGeometry();

	// Note: A paler blue than the selection, so the selection can be seen on top
	const Color light   = Color::V_LightBlue;
	const Color edge    = light.WithAlpha( 0.7f );
	const Color fill    = light.WithAlpha( 0.15f );
	auto        toWorld = [&]( u32 position ) { return TransformPoint( transform, mesh.positions[position] ); };

	// Note: A side that two faces share is only drawn once, or it would look brighter than the others
	std::unordered_set<u64> drawnSides;
	for( const Polygon& polygon : mesh.polygons )
	{
		const Vec3 first = toWorld( mesh.vertices[polygon.firstVertex].position );
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const u32  from = mesh.vertices[polygon.firstVertex + i].position;
			const u32  to   = mesh.vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position;
			const Vec3 a    = toWorld( from );
			const Vec3 b    = toWorld( to );
			if( drawnSides.insert( ( static_cast<u64>( Min( from, to ) ) << 32 ) | Max( from, to ) ).second )
			{
				debugDraw::DrawLine( a, b, edge, false );
			}
			if( i >= 1 && i + 1 < polygon.vertexCount )
			{
				debugDraw::DrawTriangle( first, a, b, fill, false );
			}
		}
	}
}

void ModelEditor::DrawWireframe( const Matrix44& transform )
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	const Entity*      camera   = FindPreviewEntity( m_CameraId );
	if( geometry == nullptr || camera == nullptr || IsMeshHidden( m_SelectedBone ) )
		return;

	// Note: Moved a bit toward the camera, or the lines would flicker with the surface under them
	const PolygonMesh& mesh    = *geometry;
	const Vec3         eye     = camera->GetPosition();
	auto               toWorld = [&]( u32 position ) {
		const Vec3 point = TransformPoint( transform, mesh.positions[position] );
		return point + ( eye - point ) * Scalar( 0.003f );
	};

	// Note: Draws a box for each vertex or a line for each edge, by the selection mode. With Through, draws them again over the model with a
	// fainter color, to show what a rectangle also selects behind
	const bool                     bBoxes = m_SelectionMode != SelectionMode::SubMesh;
	const bool                     bLines = m_SelectionMode != SelectionMode::Vertex;
	const std::vector<PolygonEdge> edges  = bLines ? ModelOperations::GetEdges( mesh ) : std::vector<PolygonEdge>();

	// Note: The selected elements are left out, as they are drawn with the highlight color
	std::vector<bool> bSelected( mesh.positions.size(), false );
	if( HasElementSelection() )
	{
		for( const u32 position : GetSelectedPositions() )
		{
			bSelected[position] = true;
		}
	}
	for( const bool bHidden : { false, true } )
	{
		if( bHidden && !m_bSelectThrough )
			continue;

		const Color color = Color::V_Black.WithAlpha( bHidden ? 0.25f : 0.6f );
		for( const PolygonEdge& edge : edges )
		{
			debugDraw::DrawLine( toWorld( edge.a ), toWorld( edge.b ), color, !bHidden );
		}
		for( u32 position = 0; bBoxes && position < mesh.positions.size(); ++position )
		{
			if( bSelected[position] )
				continue;

			DrawPointBox( toWorld( position ), eye, 0.004f, color, !bHidden );
		}
	}
}

void ModelEditor::DrawElementHighlight( const Matrix44& transform )
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	if( geometry == nullptr || IsMeshHidden( m_SelectedBone ) )
		return;

	const PolygonMesh& mesh    = *geometry;
	const Color        outline = ToColor( kColorAccentBright );
	auto               toWorld = [&]( u32 position ) { return TransformPoint( transform, mesh.positions[position] ); };

	// Note: Drawn over the model, so the selection can be seen from any side
	const Color fill = outline.WithAlpha( 0.35f );
	for( const u32 face : m_SelectedFaces )
	{
		const Polygon& polygon = mesh.polygons[face];
		const Vec3     first   = toWorld( mesh.vertices[polygon.firstVertex].position );
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const Vec3 from = toWorld( mesh.vertices[polygon.firstVertex + i].position );
			const Vec3 to   = toWorld( mesh.vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position );
			debugDraw::DrawLine( from, to, outline, false );
			if( i >= 1 && i + 1 < polygon.vertexCount )
			{
				debugDraw::DrawTriangle( first, from, to, fill, false );
			}
		}
	}

	for( const PolygonEdge& edge : m_SelectedEdges )
	{
		debugDraw::DrawLine( toWorld( edge.a ), toWorld( edge.b ), outline, false );
	}

	// Note: A box for each vertex of the selected elements, except in Sub-mesh mode
	const Entity* camera = FindPreviewEntity( m_CameraId );
	if( camera == nullptr || m_SelectionMode == SelectionMode::SubMesh || !HasElementSelection() )
		return;

	for( const u32 position : GetSelectedPositions() )
	{
		DrawPointBox( toWorld( position ), camera->GetPosition(), 0.004f, outline, false );
	}
}
void ModelEditor::DrawNormals( const Matrix44& transform )
{
	const ModelDrawData& data = m_Model.GetDrawData();
	if( data.normals.size() != data.positions.size() )
		return;

	// Note: A transform with a scale of 0 has no inverse, and then it draws nothing
	Matrix33 normalMatrix;
	if( !GetNormalMatrix( transform, normalMatrix ) )
		return;

	std::vector<const SubMeshData*> shownSubMeshes;
	const int                       selectedMesh = m_Model.GetBoneMesh( m_SelectedBone );
	for( int meshIndex = 0; meshIndex < static_cast<int>( data.meshes.size() ); ++meshIndex )
	{
		const std::vector<SubMeshData>& subMeshes = data.meshes[meshIndex].subMeshes;
		for( int subMeshIndex = 0; subMeshIndex < static_cast<int>( subMeshes.size() ); ++subMeshIndex )
		{
			const bool bMeshShown    = m_SelectedBone < 0 || selectedMesh == meshIndex;
			const bool bSubMeshShown = m_SelectedSubMesh < 0 || m_SelectedSubMesh == subMeshIndex;
			if( bMeshShown && bSubMeshShown )
			{
				shownSubMeshes.push_back( &subMeshes[subMeshIndex] );
			}
		}
	}

	std::vector<bool> bVertexShown( data.positions.size(), false );
	for( const SubMeshData* subMesh : shownSubMeshes )
	{
		const u64 end = Min<u64>( u64( subMesh->indexOffset ) + subMesh->indexCount, data.indices.size() );
		for( u64 i = subMesh->indexOffset; i < end; ++i )
		{
			if( data.indices[i] < bVertexShown.size() )
			{
				bVertexShown[data.indices[i]] = true;
			}
		}
	}

	// Note: A part of the model's size, so it looks the same on a cup and on a building
	const float length = Max( GetShownBoundingVolume().GetRadius(), 0.001f ) * 2.0f * m_NormalLength;

	for( u64 i = 0; i < data.positions.size(); ++i )
	{
		if( !bVertexShown[i] )
			continue;

		// Note: A vertex of a polygon without area can have no normal
		const Vec3 turnedNormal = normalMatrix * data.normals[i];
		if( turnedNormal.LengthSq() <= 0.0f )
			continue;

		const Vec3 worldPosition = TransformPoint( transform, data.positions[i] );
		const Vec3 worldNormal   = Normalize( turnedNormal );

		// Note: The same colors as the Normals draw mode
		const Color color( worldNormal.x * 0.5f + 0.5f, worldNormal.y * 0.5f + 0.5f, worldNormal.z * 0.5f + 0.5f );
		debugDraw::DrawLine( worldPosition, worldPosition + worldNormal * Scalar( length ), color );
	}
}

bool ModelEditor::RenameBone( int bone, const std::string& name )
{
	if( !ApplyEdit( "Rename", [bone, name]( EditableModelSource& source ) { return source.RenameBone( static_cast<u32>( bone ), name ); } ) )
		return false;

	// Note: Makes the name field of the Inspector read the new name
	m_BoneNameIndex = -1;
	return true;
}

bool ModelEditor::DeleteBone( int bone )
{
	const std::string label = std::string( "Delete " ) + GetBoneKind( bone );
	if( !ApplyEdit( label, [bone]( EditableModelSource& source ) { return source.DeleteBone( static_cast<u32>( bone ) ); } ) )
		return false;

	SelectBone( -1 );
	m_SelectedSubMesh = -1;
	m_BoneNameIndex   = -1;
	ClearElementSelection();
	return true;
}

bool ModelEditor::SetSubMeshMaterial( int bone, int subMeshIndex, const std::string& materialSlot )
{
	// Note: Doesn't use ApplyGeometryEdit, as a primitive keeps its shape and is still one
	const int meshIndex = m_Model.GetBoneMesh( bone );
	if( meshIndex < 0 || !ApplyEdit( "Change Material", [meshIndex, subMeshIndex, materialSlot]( EditableModelSource& source ) { return ModelOperations::SetMaterialSlot( source.meshes[meshIndex].geometry, subMeshIndex, materialSlot ); } ) )
		return false;

	// Note: Selects the mesh and not the sub-mesh, which can have joined another one with the same material
	SelectOnly( bone );
	return true;
}

bool ModelEditor::SplitSubMesh( int bone, int subMeshIndex )
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	u32       added     = ModelSource::kNoIndex;
	if( meshIndex < 0 || !ApplyEdit( "Split Sub-mesh", [meshIndex, subMeshIndex, &added]( EditableModelSource& source ) {
		    added = source.SplitSubMesh( static_cast<u32>( meshIndex ), static_cast<u64>( subMeshIndex ) );
		    return added != ModelSource::kNoIndex; } ) )
		return false;

	SelectBone( static_cast<int>( m_Model.GetNewBone( added ) ) );
	m_SelectedSubMesh  = -1;
	m_BoneNameIndex    = -1;
	m_bRevealSelection = true;
	ClearElementSelection();
	return true;
}

void ModelEditor::RequestRename( int bone )
{
	const ModelSource& source = m_Model.GetSource();
	if( bone < 0 || bone >= static_cast<int>( source.GetBoneCount() ) )
		return;

	m_RenameBone = bone;
	std::strncpy( m_RenameName, source.skeleton.bones[bone].name.c_str(), sizeof( m_RenameName ) - 1 );
	m_RenameName[sizeof( m_RenameName ) - 1] = '\0';
	m_bRenameRequested                       = true;
}

bool ModelEditor::DrawMaterialChoices( int bone, int subMeshIndex )
{
	const ModelDrawData& data    = m_Model.GetDrawData();
	const std::string&   current = GetDrawMesh( bone )->subMeshes[subMeshIndex].materialSlot;
	for( const std::string& choice : m_MaterialPanel.GetChoices() )
	{
		if( ImGui::MenuItem( MaterialPanel::GetSlotLabel( choice ), nullptr, choice == current ) && choice != current )
		{
			const std::string chosen = choice;
			return SetSubMeshMaterial( bone, subMeshIndex, chosen );
		}
	}
	return false;
}

bool ModelEditor::DrawBoneContextMenu( int bone )
{
	if( ImGui::MenuItem( "Rename...", "Double-click" ) )
	{
		RequestRename( bone );
	}

	bool bEdited = false;
	if( IsBoneSelected( bone ) && CanJoin() )
	{
		ImGui::Separator();
		if( ImGui::MenuItem( "Join" ) )
		{
			JoinSelection( false );
			bEdited = true;
		}
		ShowTooltip( "Moves the other selected meshes into the active one, the last picked, where they are, like Blender's Join" );
		if( ImGui::MenuItem( "Join and Weld" ) )
		{
			JoinSelection( true );
			bEdited = true;
		}
		ShowTooltip( "Joins them, then merges the vertices they share and takes out the faces left doubled on them" );
	}

	ImGui::Separator();
	if( ImGui::MenuItem( "Delete" ) )
	{
		bEdited = DeleteBone( bone );
	}
	return bEdited;
}

bool ModelEditor::DrawSubMeshContextMenu( int bone, int subMeshIndex )
{
	bool bEdited = false;
	if( ImGui::BeginMenu( "Material" ) )
	{
		bEdited = DrawMaterialChoices( bone, subMeshIndex );
		ImGui::EndMenu();
	}

	if( ImGui::MenuItem( "Split into its own mesh", nullptr, false, GetDrawMesh( bone )->subMeshes.size() > 1 ) )
	{
		bEdited = SplitSubMesh( bone, subMeshIndex );
	}
	return bEdited;
}

bool ModelEditor::DrawBoneRow( int bone, bool bSkeleton )
{
	const MeshData*        mesh     = GetDrawMesh( bone );
	const std::vector<int> children = GetRowChildren( bone, bSkeleton );
	ImGuiTreeNodeFlags     flags    = ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_AllowOverlap;
	if( children.empty() && ( mesh == nullptr || mesh->subMeshes.empty() ) )
	{
		flags |= ImGuiTreeNodeFlags_Leaf;
	}
	if( IsRowSelected( bone ) )
	{
		flags |= ImGuiTreeNodeFlags_Selected;
	}

	// Note: After a click in the Viewport, opens the rows that contain the selected one and scrolls to it
	const bool bRevealHere = m_bRevealSelection && bone == m_SelectedBone;
	if( bSkeleton && m_SkeletonOpenRequest != 0 )
	{
		ImGui::SetNextItemOpen( m_SkeletonOpenRequest > 0 );
	}
	if( m_bRevealSelection && IsSelectionInside( bone ) )
	{
		ImGui::SetNextItemOpen( true );
	}

	ImGui::PushStyleColor( ImGuiCol_Text, ImGui::GetStyleColorVec4( IsMeshHidden( bone ) ? ImGuiCol_TextDisabled : ImGuiCol_Text ) );
	const bool bOpen = ImGui::TreeNodeEx( reinterpret_cast<void*>( static_cast<intptr_t>( bone ) ), flags, "%s", GetRowLabel( bone ).c_str() );
	ImGui::PopStyleColor();
	DrawShapeFrame( bone );
	if( bRevealHere )
	{
		ImGui::SetScrollHereY();
		m_bRevealSelection = false;
	}

	m_ShownRowsBuilding.push_back( bone );
	if( ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen() )
	{
		OnRowClicked( bone );
	}

	// Note: A double click renames, like in Blender's outliner
	if( ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked( ImGuiMouseButton_Left ) && !ImGui::IsItemToggledOpen() )
	{
		RequestRename( bone );
	}

	bool bEdited = false;
	if( ImGui::BeginPopupContextItem() )
	{
		// Note: A right click on a selected row keeps the selection, like in Windows Explorer
		if( ImGui::IsWindowAppearing() && !IsBoneSelected( bone ) )
		{
			SelectOnly( bone );
		}
		bEdited = DrawBoneContextMenu( bone );
		ImGui::EndPopup();
	}
	if( mesh != nullptr && !bEdited )
	{
		DrawRowEye( bone );
	}

	if( !bOpen )
		return bEdited;

	bEdited = bEdited || DrawSubMeshRows( bone );
	for( u64 i = 0; i < children.size() && !bEdited; ++i )
	{
		bEdited = DrawBoneRow( children[i], bSkeleton );
	}
	ImGui::TreePop();
	return bEdited;
}

std::vector<int> ModelEditor::GetRowChildren( int bone, bool bSkeleton ) const
{
	const ModelSource& source = m_Model.GetSource();
	std::vector<int>   children;
	for( int child = 0; child < static_cast<int>( source.GetBoneCount() ); ++child )
	{
		if( source.skeleton.bones[child].parent == static_cast<u32>( bone ) && source.bones[child].bJoint == bSkeleton )
		{
			children.push_back( child );
		}
	}
	return children;
}

bool ModelEditor::IsRowSelected( int bone ) const
{
	// Note: In Edit mode, the row of a mesh is selected while some of its elements are
	if( m_EditorMode == EditorMode::Edit && m_Model.GetBoneMesh( bone ) >= 0 )
		return HasElementsIn( bone );

	const bool bSubMeshInstead = bone == m_SelectedBone && m_SelectedSubMesh >= 0;
	return IsBoneSelected( bone ) && !bSubMeshInstead;
}

bool ModelEditor::IsSelectionInside( int bone ) const
{
	if( m_SelectedBone < 0 )
		return false;
	if( bone == m_SelectedBone )
		return m_SelectedSubMesh >= 0;

	// Note: The limit of steps stops a broken loop of parents
	const ModelSource& source = m_Model.GetSource();
	u32                parent = source.skeleton.bones[m_SelectedBone].parent;
	for( u64 steps = 0; parent < source.GetBoneCount() && steps <= source.GetBoneCount(); ++steps )
	{
		if( parent == static_cast<u32>( bone ) )
			return true;

		parent = source.skeleton.bones[parent].parent;
	}
	return false;
}

std::string ModelEditor::GetRowName( int bone ) const
{
	const std::string& name = m_Model.GetSource().skeleton.bones[bone].name;
	return name.empty() ? "(unnamed)" : name;
}

const char* ModelEditor::GetShapeName( int bone ) const
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	return meshIndex >= 0 ? PolygonPrimitives::GetName( m_Model.GetSource().meshStates[meshIndex].primitive.shape ) : "";
}

std::string ModelEditor::GetRowLabel( int bone ) const
{
	const ModelSource& source    = m_Model.GetSource();
	const int          meshIndex = m_Model.GetBoneMesh( bone );
	const std::string  name      = GetRowName( bone ) + "  ";
	if( meshIndex >= 0 )
	{
		const std::string shape     = GetShapeName( bone );
		const std::string triangles = std::to_string( GetMeshTriangleCount( *GetDrawMesh( bone ) ) ) + " tris";
		const bool        bSkinned  = !source.meshes[meshIndex].skin.IsEmpty();
		return name + ( shape.empty() ? "" : shape + "  " ) + triangles + ( bSkinned ? ", skinned" : "" );
	}
	if( !source.bones[bone].bJoint )
		return name;

	return name + ( source.bones[bone].Editor_bExtra ? "own bone" : "bone" ) + ( source.bones[bone].Editor_bDeform ? "" : ", no deform" );
}

void ModelEditor::DrawShapeFrame( int bone ) const
{
	const char* shape = GetShapeName( bone );
	if( *shape == '\0' )
		return;

	const ImVec2 rowMin = ImGui::GetItemRectMin();
	const float  left   = rowMin.x + ImGui::GetTreeNodeToLabelSpacing() + ImGui::CalcTextSize( ( GetRowName( bone ) + "  " ).c_str() ).x;
	const float  right  = left + ImGui::CalcTextSize( shape ).x;
	ImGui::GetWindowDrawList()->AddRect( ImVec2( left - 3.0f, rowMin.y + 1.0f ), ImVec2( right + 3.0f, ImGui::GetItemRectMax().y - 1.0f ), ImGui::GetColorU32( ImGuiCol_TextDisabled ), 3.0f );
}

void ModelEditor::DrawRowEye( int bone )
{
	const bool  bHidden = IsMeshHidden( bone );
	const float size    = ImGui::GetFrameHeight();
	ImGui::SameLine();
	ImGui::SetCursorPosX( ImGui::GetCursorPosX() + Max( ImGui::GetContentRegionAvail().x - size, 0.0f ) );
	ImGui::PushID( bone );
	if( DrawEyeButton( !bHidden ) )
	{
		SetMeshHidden( bone, !bHidden );
	}
	ShowTooltip( bHidden ? "Show the mesh" : "Hide the mesh, it can't be selected while hidden" );
	ImGui::PopID();
}

std::vector<int> ModelEditor::GetRowRange( int bone ) const
{
	const int anchor = IndexOf( m_ShownRows, m_RowAnchor );
	const int here   = IndexOf( m_ShownRows, bone );
	if( !ImGui::GetIO().KeyShift || anchor < 0 || here < 0 )
		return {};

	std::vector<int> rows( m_ShownRows.begin() + Min( anchor, here ), m_ShownRows.begin() + Max( anchor, here ) + 1 );
	std::erase( rows, bone );
	rows.push_back( bone );
	return rows;
}

void ModelEditor::OnRowClicked( int bone )
{
	// Note: In Edit mode, the row of a mesh selects all of its elements. Any other row is selected alone
	const bool             bWholeMesh = m_EditorMode == EditorMode::Edit && m_Model.GetBoneMesh( bone ) >= 0 && !IsMeshHidden( bone );
	const bool             bSeveral   = bWholeMesh || m_EditorMode == EditorMode::Object;
	const bool             bToggle    = bSeveral && ImGui::GetIO().KeyCtrl;
	const std::vector<int> range      = bSeveral ? GetRowRange( bone ) : std::vector<int>();
	if( range.empty() )
	{
		m_RowAnchor = bone;
	}

	if( bWholeMesh && range.empty() )
	{
		SelectWholeMesh( bone, bToggle ? RowClick::Toggle : RowClick::Replace );
		return;
	}
	if( bWholeMesh )
	{
		ClearElementSelection();
		for( const int row : range )
		{
			if( m_Model.GetBoneMesh( row ) >= 0 && !IsMeshHidden( row ) )
			{
				SelectWholeMesh( row, RowClick::Add );
			}
		}
		return;
	}

	if( !range.empty() )
	{
		SelectBone( -1 );
		for( const int row : range )
		{
			ToggleBone( row );
		}
	}
	else if( bToggle )
	{
		ToggleBone( bone );
	}
	else
	{
		SelectBone( bone );
	}
	m_SelectedSubMesh = -1;
	ClearElementSelection();
}

bool ModelEditor::DrawSubMeshRows( int bone )
{
	const MeshData* mesh = GetDrawMesh( bone );
	if( mesh == nullptr )
		return false;

	bool bEdited = false;
	for( int subMeshIndex = 0; subMeshIndex < static_cast<int>( mesh->subMeshes.size() ) && !bEdited; ++subMeshIndex )
	{
		const SubMeshData& subMesh = mesh->subMeshes[subMeshIndex];
		const std::string  label   = std::string( MaterialPanel::GetSlotLabel( subMesh.materialSlot ) ) + "  " + std::to_string( subMesh.indexCount / 3 ) + " tris";

		ImGui::PushID( bone * 1000 + subMeshIndex );
		if( ImGui::Selectable( label.c_str(), bone == m_SelectedBone && subMeshIndex == m_SelectedSubMesh ) )
		{
			SelectOnly( bone, subMeshIndex );
		}
		if( ImGui::BeginPopupContextItem() )
		{
			if( ImGui::IsWindowAppearing() )
			{
				SelectOnly( bone, subMeshIndex );
			}
			bEdited = DrawSubMeshContextMenu( bone, subMeshIndex );
			ImGui::EndPopup();
		}
		ImGui::PopID();
	}
	return bEdited;
}

void ModelEditor::DrawModelPanel()
{
	if( ImGui::Begin( kModelWindow ) )
	{
		DrawModelContents();
	}
	ImGui::End();
}

void ModelEditor::DrawModelContents()
{
	if( m_Model.IsEmpty() )
	{
		ImGui::TextDisabled( "No model, use File > Load, Import or Add" );
		return;
	}

	ImGui::Text( "%s%s", m_Model.GetName().c_str(), m_Model.IsModified() ? " *" : "" );
	ImGui::TextDisabled( "%s, %s", AssetFolders::GetName( m_Model.GetFolder() ).c_str(), m_Model.GetSourcePath().empty() ? "not saved as a .gmodel yet" : "saved as a .gmodel" );
	ShowTooltip( "Its assets folder, " + m_Model.GetFolder() );
	ImGui::Separator();

	const bool bBones = ModelOperations::HasJoints( m_Model.GetSource() );
	m_ShownRowsBuilding.clear();

	// Note: The meshes use half of the panel at most, when there is a skeleton below
	ImGui::SeparatorText( "Meshes" );
	if( bBones )
	{
		ImGui::SetNextWindowSizeConstraints( ImVec2( 0.0f, ImGui::GetFrameHeightWithSpacing() ), ImVec2( FLT_MAX, ImGui::GetContentRegionAvail().y * 0.5f ) );
	}
	bool bEdited = false;
	if( ImGui::BeginChild( "##Meshes", ImVec2( 0.0f, 0.0f ), bBones ? ImGuiChildFlags_AutoResizeY : ImGuiChildFlags_None ) )
	{
		bEdited = DrawRows( false );
	}
	ImGui::EndChild();

	if( bBones && !bEdited )
	{
		ImGui::SeparatorText( "Skeleton" );
		DrawSkeletonPicker();
		DrawEditSkeletonButton();
		DrawSkeletonButtons();
		if( ImGui::BeginChild( "##Skeleton" ) )
		{
			DrawRows( true );
		}
		ImGui::EndChild();
		m_SkeletonOpenRequest = 0;
	}
	m_ShownRows = m_ShownRowsBuilding;
}

bool ModelEditor::DrawRows( bool bSkeleton )
{
	// Note: A bone whose parent is in the other section starts a tree of its own
	const ModelSource& source  = m_Model.GetSource();
	bool               bEdited = false;
	for( int bone = 0; bone < static_cast<int>( source.GetBoneCount() ) && !bEdited; ++bone )
	{
		const u32  parent  = source.skeleton.bones[bone].parent;
		const bool bIsRoot = parent >= source.GetBoneCount() || source.bones[parent].bJoint != bSkeleton;
		if( source.bones[bone].bJoint == bSkeleton && bIsRoot )
		{
			bEdited = DrawBoneRow( bone, bSkeleton );
		}
	}

	if( ImGui::IsWindowHovered() && ImGui::IsMouseClicked( ImGuiMouseButton_Left ) && !ImGui::IsAnyItemHovered() )
	{
		SelectOnly( -1 );
	}
	return bEdited;
}

void ModelEditor::DrawSkeletonPicker()
{
	const std::string name     = m_Model.GetSource().skeletonName;
	const std::string label    = name.empty() ? "New file" : name + ".skel" + ( m_Model.IsSkeletonChanged() ? " *" : "" );
	bool              bNewFile = false;
	ImGui::SetNextItemWidth( -FLT_MIN );
	if( ImGui::BeginCombo( "##SkeletonFile", label.c_str() ) )
	{
		if( ImGui::IsWindowAppearing() )
		{
			m_SkeletonNames = m_Model.GetSkeletonNames();
		}
		for( const std::string& other : m_SkeletonNames )
		{
			if( ImGui::Selectable( ( other + ".skel" ).c_str(), other == name ) && other != name && m_Model.UseSkeleton( other ) )
			{
				FollowMovedBones();
				OnModelEdited();
			}
		}
		if( !m_SkeletonNames.empty() )
		{
			ImGui::Separator();
		}
		bNewFile = ImGui::Selectable( "New..." );
		ImGui::EndCombo();
	}
	ShowTooltip( "The .skel file with the names of the bones and which one each is under. Models with the same one can use the same clips. With a * its bones changed here, and saving the model writes them. Choosing another one adds its bones to the model" );

	if( bNewFile )
	{
		m_SkeletonName[0] = '\0';
		ImGui::OpenPopup( kNewSkeletonPopup );
	}
	DrawNewSkeletonPopup();
}

void ModelEditor::DrawNewSkeletonPopup()
{
	if( !ImGui::BeginPopupModal( kNewSkeletonPopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
		return;

	if( EditorShell::DrawNamePrompt( "Create", m_SkeletonName, sizeof( m_SkeletonName ) ) && !m_Model.MakeNewSkeleton( m_SkeletonName ) )
	{
		GAIA_ERROR( "Model Editor: there is already a {}.skel", m_SkeletonName );
	}
	ImGui::EndPopup();
}

void ModelEditor::DrawEditSkeletonButton()
{
	// Note: One without a file yet has no one else that uses it
	if( !m_Model.HasSkeletonFile() )
		return;

	const bool bEdit = !m_Model.IsSkeletonLocked();
	if( ToggleButton( "Edit skeleton", bEdit, "Allows to rename and delete the bones of the skeleton, to change the one each is under, and to add others. While it is off, new bones are only of this model, and the clips don't move them" ) )
	{
		m_Model.SetEditSkeleton( !bEdit );
		FindSkeletonUsers();
	}
	if( bEdit && !m_SkeletonUsers.empty() )
	{
		ShowWrappedNote( "Also used by " + m_SkeletonUsers );
	}
}

void ModelEditor::FindSkeletonUsers()
{
	m_SkeletonUsers.clear();
	for( const std::string& user : m_Model.FindSkeletonUsers() )
	{
		m_SkeletonUsers += ( m_SkeletonUsers.empty() ? "" : ", " ) + user;
	}
}

void ModelEditor::DrawLockedSkeletonPopup()
{
	const std::string edit = m_Model.TakeLockedEdit();
	if( !edit.empty() )
	{
		m_LockedEdit = edit;
		FindSkeletonUsers();
		ImGui::OpenPopup( kLockedSkeletonPopup );
	}
	if( !ImGui::BeginPopupModal( kLockedSkeletonPopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
		return;

	ImGui::TextUnformatted( m_LockedEdit.c_str() );
	ImGui::TextUnformatted( m_SkeletonUsers.empty() ? "No other files use it" : ( "Also used by " + m_SkeletonUsers ).c_str() );
	ImGui::TextDisabled( "To change it, turn on Edit skeleton and repeat the edit" );
	if( ImGui::Button( "Edit skeleton" ) )
	{
		m_Model.SetEditSkeleton( true );
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if( ImGui::Button( "Cancel" ) || ImGui::IsKeyPressed( ImGuiKey_Escape ) )
	{
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

void ModelEditor::DrawSkeletonButtons()
{
	if( ToggleButton( "Draw bones", m_bDrawSkeleton, "Draws the skeleton over the model, a bone from each joint to its children, the selected one in blue" ) )
	{
		m_bDrawSkeleton = !m_bDrawSkeleton;
	}
	ImGui::SameLine();
	if( ToggleButton( "Expand all", false, "Opens every bone of the list" ) )
	{
		m_SkeletonOpenRequest = 1;
	}
	ImGui::SameLine();
	if( ToggleButton( "Collapse all", false, "Closes every bone of the list" ) )
	{
		m_SkeletonOpenRequest = -1;
	}
	ImGui::SameLine();
	if( ToggleButton( "Weights", m_bShowWeights, "Colors the skinned meshes by how much the last selected bone moves them, blue for none to red for all, bending with the pose" ) )
	{
		m_bShowWeights = !m_bShowWeights;
	}

	const bool bPose = m_AnimationPanel.IsTestPoseOn();
	ImGui::SameLine();
	ImGui::BeginDisabled( m_AnimationPanel.IsClipShown() );
	if( ToggleButton( "Pose", bPose, "Like Blender's Pose Position, turning or moving a bone with the gizmo poses it and the skinned meshes bend with their weights, to test them. The rest pose doesn't change, and the pose isn't saved or undone. Off while a clip is shown" ) )
	{
		SetTestPose( !bPose );
	}
	ImGui::EndDisabled();
	if( !m_AnimationPanel.IsTestPoseOn() )
		return;

	ImGui::SameLine();
	if( ToggleButton( "Reset Pose", false, "Puts every bone back at rest" ) )
	{
		m_AnimationPanel.ResetTestPose();
	}
}

void ModelEditor::DrawHelpMenu()
{
	if( ImGui::BeginMenu( "Help" ) )
	{
		if( ImGui::MenuItem( "Shortcuts", nullptr, m_bShowShortcuts ) )
		{
			m_bShowShortcuts = !m_bShowShortcuts;
		}
		ImGui::EndMenu();
	}
}

void ModelEditor::DrawShortcuts()
{
	if( !m_bShowShortcuts )
		return;

	struct Shortcut
	{
		const char* keys;
		const char* effect;
	};
	struct Section
	{
		const char*                     title;
		std::initializer_list<Shortcut> shortcuts;
	};
	const Section sections[] = {
	    { "Camera",
	      { { "Right drag", "Orbit camera: orbit around the target. Free camera: look around" },
	        { "Middle drag", "Orbit camera: pan" },
	        { "Wheel", "Orbit camera: zoom" },
	        { "Right held + W A S D, Q / E", "Free camera: move, down / up, Shift faster" },
	        { "F", "Frame the model" },
	        { "F1 / F2 / F3", "Front / Right / Top view, Ctrl for Back / Left / Bottom" },
	        { "F4", "Orthographic or perspective" } } },
	    { "Selecting",
	      { { "Click", "Select what is under the mouse, empty space clears" },
	        { "Ctrl + click", "Add to the selection, or take off what is in it" },
	        { "Drag", "Select what is inside the rectangle, Ctrl adds it" },
	        { "A / Alt+A", "Select everything / nothing" },
	        { "Alt+Z", "Through: a rectangle also takes what is hidden" },
	        { "Tab", "Object or Edit mode" },
	        { "1 / 2 / 3 / 4", "Edit mode on vertices / edges / faces / sub-meshes" },
	        { "Model panel: Ctrl + click", "Add the row or take it off" },
	        { "Model panel: Shift + click", "Select the rows from the last one clicked" },
	        { "Model panel: double-click", "Rename" } } },
	    { "Editing",
	      { { "Q / W / E / R", "Gizmo: none / move / turn / scale, like Unity" },
	        { "Right click", "The menu of what can be done here: add, extrude, merge, parent, delete" },
	        { "Delete", "Delete the selection" },
	        { "Ctrl+Z / Ctrl+Y", "Undo / redo" },
	        { "Ctrl+S", "Save" } } },
	};

	ImGui::SetNextWindowSize( ImVec2( 520.0f * GetDisplayScale(), 0.0f ), ImGuiCond_FirstUseEver );
	if( ImGui::Begin( "Shortcuts", &m_bShowShortcuts ) )
	{
		for( const Section& section : sections )
		{
			ImGui::SeparatorText( section.title );
			if( ImGui::BeginTable( section.title, 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp ) )
			{
				for( const Shortcut& shortcut : section.shortcuts )
				{
					ImGui::TableNextRow();
					ImGui::TableNextColumn();
					ImGui::TextUnformatted( shortcut.keys );
					ImGui::TableNextColumn();
					ImGui::TextWrapped( "%s", shortcut.effect );
				}
				ImGui::EndTable();
			}
		}
		ImGui::TextDisabled( "The letters wait while a held mouse button moves the camera" );
	}
	ImGui::End();
}

void ModelEditor::DrawRenamePopup()
{
	constexpr const char* kRenamePopup = "Rename Mesh";
	if( m_bRenameRequested )
	{
		m_bRenameRequested = false;
		ImGui::OpenPopup( kRenamePopup );
	}

	if( ImGui::BeginPopupModal( kRenamePopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		if( DrawNamePrompt( "Rename", m_RenameName, sizeof( m_RenameName ) ) )
		{
			RenameBone( m_RenameBone, m_RenameName );
		}
		ImGui::EndPopup();
	}
}

void ModelEditor::DrawInspector()
{
	const bool bVisible = ImGui::Begin( kInspectorWindow );

	// Note: Selects the tab of the Inspector at the start, as the Asset tab is docked at the same place
	if( m_bShowInspectorTab && ImGui::IsWindowDocked() )
	{
		ImGui::SetWindowFocus();
		m_bShowInspectorTab = false;
	}
	if( bVisible )
	{
		DrawInspectorContents();
	}
	ImGui::End();
}

void ModelEditor::DrawInspectorContents()
{
	if( m_Model.IsEmpty() )
	{
		ImGui::TextDisabled( "No model" );
		return;
	}

	// Note: Each section has its own ID, so two sections can have fields with the same label
	ImGui::PushID( "Properties" );
	DrawSelectionProperties();
	ImGui::PopID();

	ImGui::PushID( "Transform" );
	DrawTransformTools();
	ImGui::PopID();

	ImGui::PushID( "Weights" );
	DrawWeightTools();
	ImGui::PopID();

	ImGui::PushID( "Operations" );
	DrawSelectionOperations();
	ImGui::PopID();
}

void ModelEditor::DrawSelectionProperties()
{
	const bool bElements = HasElementSelection();
	if( !bElements && m_SelectedBone < 0 )
	{
		ShowWrappedNote( "Nothing selected. Click the model or a row of the Model panel, the Asset tab has the whole model's tools" );
		return;
	}

	const bool  bSubMesh = !bElements && m_SelectedSubMesh >= 0;
	const char* title    = "Sub-mesh";
	if( bElements )
	{
		title = ModelSelection::GetModeName( m_SelectionMode );
	}
	else if( !bSubMesh )
	{
		title = GetBoneKind( m_SelectedBone );
	}
	if( !BeginSection( title ) )
		return;

	if( !m_OtherSelectedBones.empty() )
	{
		ImGui::TextDisabled( "%llu selected, this is the last one picked", static_cast<unsigned long long>( m_OtherSelectedBones.size() + 1 ) );
	}

	if( bElements )
	{
		DrawElementProperties();
	}
	else if( bSubMesh )
	{
		DrawSubMeshProperties();
	}
	else
	{
		DrawBoneProperties();
	}
}

void ModelEditor::DrawElementProperties()
{
	// Note: With elements of several meshes, it only shows how many there are
	if( !m_OtherElements.empty() )
	{
		u64 count = 0;
		for( const auto& [bone, elements] : GetElementMeshes() )
		{
			count += elements.vertices.size() + elements.edges.size() + elements.faces.size();
		}
		ImGui::Text( "%llu selected in %llu meshes, %llu vertices", static_cast<unsigned long long>( count ), static_cast<unsigned long long>( m_OtherElements.size() + 1 ), static_cast<unsigned long long>( CountSelectedPositions() ) );
		return;
	}

	// Note: In the space of the bone, without the pending transform
	if( m_SelectedVertices.size() == 1 )
	{
		DrawVertexProperties( m_SelectedVertices[0] );
	}
	else if( m_SelectedEdges.size() == 1 )
	{
		const PolygonMesh& mesh = *GetSelectedGeometry();
		const PolygonEdge& edge = m_SelectedEdges[0];
		ImGui::Text( "Edge between vertices %u and %u", edge.a, edge.b );
		ImGui::Text( "Length %.4f", mesh.positions[edge.a].Distance( mesh.positions[edge.b] ) );
	}
	else if( m_SelectedFaces.size() == 1 )
	{
		DrawFaceProperties( m_SelectedFaces[0] );
	}
	else
	{
		const u64 count = m_SelectedVertices.size() + m_SelectedEdges.size() + m_SelectedFaces.size();
		ImGui::Text( "%llu selected, %llu vertices", static_cast<unsigned long long>( count ), static_cast<unsigned long long>( GetSelectedPositions().size() ) );
	}
}

void ModelEditor::DrawVertexProperties( u32 vertex ) const
{
	const PolygonMesh&       mesh     = *GetSelectedGeometry();
	const ModelSource::Skin& skin     = m_Model.GetSource().meshes[m_Model.GetBoneMesh( m_SelectedBone )].skin;
	const Vec3&              position = mesh.positions[vertex];
	ImGui::Text( "Vertex %u", vertex );
	ImGui::Text( "Position %.4f, %.4f, %.4f", position.x, position.y, position.z );
	ImGui::Text( "In %u faces", ModelSelection::CountFacesAtVertex( mesh, vertex ) );
	if( !skin.IsEmpty() && vertex < mesh.weights.size() )
	{
		ImGui::Text( "Moved by %llu bones", static_cast<unsigned long long>( mesh.weights[vertex].size() ) );
	}
}

void ModelEditor::DrawFaceProperties( u32 face )
{
	const Polygon& polygon = GetSelectedGeometry()->polygons[face];
	ImGui::Text( "Face %u", face );
	ImGui::Text( "%u vertices, %u triangles", polygon.vertexCount, polygon.vertexCount - 2 );
	ImGui::Text( "Material %s", MaterialPanel::GetSlotLabel( polygon.materialSlot ) );
	ImGui::SameLine();
	if( ImGui::SmallButton( "Edit" ) )
	{
		m_MaterialPanel.RequestEdit( polygon.materialSlot );
	}
	ShowTooltip( "Opens the face's material to change its colors and textures" );
}

void ModelEditor::DrawSubMeshProperties()
{
	// Note: Copied, as choosing another material changes the draw data
	const MeshData&    mesh         = *GetDrawMesh( m_SelectedBone );
	const SubMeshData& subMesh      = mesh.subMeshes[m_SelectedSubMesh];
	const std::string  materialSlot = subMesh.materialSlot;
	ImGui::Text( "In mesh %s", mesh.name.empty() ? "(unnamed)" : mesh.name.c_str() );
	ImGui::Text( "%u triangles", subMesh.indexCount / 3 );

	const ImGuiStyle& style        = ImGui::GetStyle();
	const float       buttonsWidth = ImGui::CalcTextSize( "Edit New" ).x + style.FramePadding.x * 4.0f + style.ItemSpacing.x * 2.0f;
	const float       labelWidth   = ImGui::CalcTextSize( "Material" ).x + style.ItemInnerSpacing.x;
	ImGui::SetNextItemWidth( Max( ImGui::GetContentRegionAvail().x - buttonsWidth - labelWidth, 60.0f ) );
	const bool bMaterialOpen = ImGui::BeginCombo( "##Material", MaterialPanel::GetSlotLabel( materialSlot ) );
	ShowTooltip( "Draws the sub-mesh with another of the model's materials or its .mtl libraries'. It joins a sub-mesh of the same mesh that already uses it" );
	if( bMaterialOpen )
	{
		DrawMaterialChoices( m_SelectedBone, m_SelectedSubMesh );
		ImGui::EndCombo();
	}
	ImGui::SameLine();
	if( ImGui::Button( "Edit" ) )
	{
		m_MaterialPanel.RequestEdit( materialSlot );
	}
	ShowTooltip( "Opens the material to change its colors and textures" );
	ImGui::SameLine();
	if( ImGui::Button( "New" ) )
	{
		m_MaterialPanel.RequestNew( m_SelectedBone, m_SelectedSubMesh );
	}
	ShowTooltip( "Makes a new material in the project's materials folder, in a .mtl of its own, and gives it to the sub-mesh" );
	ImGui::SameLine();
	ImGui::TextUnformatted( "Material" );
}

void ModelEditor::DrawBoneProperties()
{
	const int bone = m_SelectedBone;
	DrawNameField( bone );

	const ModelSource& source    = m_Model.GetSource();
	const int          meshIndex = m_Model.GetBoneMesh( bone );
	if( meshIndex >= 0 )
	{
		const MeshData& mesh = *GetDrawMesh( bone );
		ImGui::Text( "%llu sub-meshes, %llu triangles", static_cast<unsigned long long>( mesh.subMeshes.size() ), static_cast<unsigned long long>( GetMeshTriangleCount( mesh ) ) );
		DrawPrimitiveProperties( bone );
		const ModelSource::Skin& skin = source.meshes[meshIndex].skin;
		if( !skin.IsEmpty() )
		{
			ImGui::Text( "Skinned to %llu bones", static_cast<unsigned long long>( skin.bones.size() ) );
		}
	}

	u64 movedVertices = 0;
	u64 movedMeshes   = 0;
	for( const ModelSource::Mesh& mesh : source.meshes )
	{
		for( u32 skinBone = 0; skinBone < mesh.skin.bones.size(); ++skinBone )
		{
			if( mesh.skin.bones[skinBone].bone == static_cast<u32>( bone ) )
			{
				++movedMeshes;
				movedVertices += CountMovedVertices( mesh.geometry, skinBone );
			}
		}
	}
	if( movedMeshes > 0 )
	{
		ImGui::Text( "Moves %llu vertices of %llu meshes", static_cast<unsigned long long>( movedVertices ), static_cast<unsigned long long>( movedMeshes ) );
	}
	if( source.bones[bone].bBound )
	{
		ImGui::TextDisabled( "In the bind pose" );
	}
}

void ModelEditor::DrawNameField( int bone )
{
	// Note: Reads the name of the bone again when another one is selected or its name changes
	if( m_BoneNameIndex != bone )
	{
		m_BoneNameIndex = bone;
		std::strncpy( m_BoneName, m_Model.GetSource().skeleton.bones[bone].name.c_str(), sizeof( m_BoneName ) - 1 );
		m_BoneName[sizeof( m_BoneName ) - 1] = '\0';
	}

	Inspector::PropertyLabel( "Name" );
	ImGui::InputText( "##Name", m_BoneName, sizeof( m_BoneName ) );
	ShowTooltip( "Renames it once you press Enter or click away, double-clicking its row in the Model panel and the row's menu rename it too" );
	if( ImGui::IsItemDeactivatedAfterEdit() )
	{
		RenameBone( bone, m_BoneName );
	}
}

void ModelEditor::DrawPrimitiveProperties( int bone )
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	if( meshIndex < 0 )
		return;

	PrimitiveParameters parameters = m_Model.GetSource().meshStates[meshIndex].primitive;
	if( parameters.shape == PrimitiveShape::None )
		return;

	// Note: The sizes of the primitive, like in a parametric object of 3ds Max. The changes of one drag are one undo step
	const char* name = PolygonPrimitives::GetName( parameters.shape );
	ImGui::SeparatorText( name );
	bool bChanged   = false;
	auto editLength = [&bChanged]( const char* label, float& value, const char* tooltip ) {
		Inspector::PropertyLabel( label );
		const std::string id = std::string( "##" ) + label;
		bChanged |= ImGui::DragFloat( id.c_str(), &value, 0.01f, 0.001f, 1000.0f, "%.3f", ImGuiSliderFlags_AlwaysClamp );
		ShowTooltip( tooltip );
	};
	auto editTop = [&bChanged]( const char* label, float& value ) {
		Inspector::PropertyLabel( label );
		const std::string id = std::string( "##" ) + label;
		bChanged |= ImGui::DragFloat( id.c_str(), &value, 0.005f, 0.01f, 100.0f, "x %.2f", ImGuiSliderFlags_AlwaysClamp );
		ShowTooltip( "How many times the bottom's size. Under 1 it gets thinner toward the top" );
	};
	auto editCount = [&bChanged]( const char* label, u32& value, int minimum, const char* tooltip ) {
		Inspector::PropertyLabel( label );
		const std::string id    = std::string( "##" ) + label;
		int               count = static_cast<int>( value );
		if( ImGui::DragInt( id.c_str(), &count, 0.2f, minimum, 256, "%d", ImGuiSliderFlags_AlwaysClamp ) )
		{
			value    = static_cast<u32>( count );
			bChanged = true;
		}
		ShowTooltip( tooltip );
	};

	switch( parameters.shape )
	{
	case PrimitiveShape::Cube:
		editLength( "Width", parameters.size.x, "Along X, in the mesh's own space" );
		editLength( "Height", parameters.size.y, "Along Y" );
		editLength( "Depth", parameters.size.z, "Along Z" );
		editTop( "Top width", parameters.topScale.x );
		editTop( "Top depth", parameters.topScale.y );
		break;
	case PrimitiveShape::UVSphere:
		editLength( "Radius", parameters.radius, "From the center to the surface" );
		editCount( "Segments", parameters.segments, 3, "Faces around the equator" );
		editCount( "Rings", parameters.rings, 2, "Bands of faces from pole to pole" );
		break;
	case PrimitiveShape::Cylinder:
		editLength( "Radius", parameters.radius, "From the axis to the sides, at the bottom" );
		editTop( "Top radius", parameters.topScale.x );
		editLength( "Depth", parameters.depth, "From one cap to the other, along Y" );
		editCount( "Sides", parameters.segments, 3, "Vertices around each cap" );
		editCount( "Height segments", parameters.rings, 1, "Bands of faces along the sides, each a loop that can be scaled on its own" );
		break;
	case PrimitiveShape::Capsule:
		editLength( "Radius", parameters.radius, "Of the round end at the bottom. Both ends have to fit in the depth" );
		editTop( "Top radius", parameters.topScale.x );
		editLength( "Depth", parameters.depth, "From end to end, along Y" );
		editCount( "Sides", parameters.segments, 3, "Faces around it" );
		editCount( "Rings", parameters.rings, 1, "Bands of faces of each round end" );
		break;
	default:
		break;
	}
	ImGui::TextDisabled( "Editing its vertices or faces makes it a plain mesh" );
	if( !bChanged )
		return;

	if( !m_Model.IsLiveEditing() )
	{
		m_Model.BeginLiveEdit( std::string( "Change " ) + name );
	}
	const u32 index = static_cast<u32>( meshIndex );
	m_Model.UpdateLiveEdit( [index, &parameters]( EditableModelSource& source ) { source.SetPrimitive( index, parameters ); } );
	OnModelEdited();
}

void ModelEditor::DrawSelectionOperations()
{
	// Note: Only for faces, as vertices and edges can only be moved, with the Transform section
	const std::vector<std::pair<int, ElementSelection>> elementMeshes = GetElementMeshes();
	const bool                                          bFaces        = std::any_of( elementMeshes.begin(), elementMeshes.end(), []( const auto& entry ) { return !entry.second.faces.empty(); } );
	const bool                                          bBone         = !HasElementSelection() && m_SelectedBone >= 0;
	if( ( !bFaces && !bBone ) || !BeginSection( "Operations" ) )
		return;

	if( bFaces )
	{
		DrawFaceOperations( elementMeshes );
		return;
	}

	if( GetSelectedGeometry() != nullptr )
	{
		DrawSmoothingOperations();
	}
	if( m_SelectedSubMesh < 0 )
	{
		DrawBoneOperations( m_SelectedBone );
		return;
	}

	ImGui::BeginDisabled( GetDrawMesh( m_SelectedBone )->subMeshes.size() < 2 );
	if( ToolButton( "Split into its own mesh", "Moves the sub-mesh into a new mesh, on a bone of its own beside this one's. Needs at least two sub-meshes" ) )
	{
		SplitSubMesh( m_SelectedBone, m_SelectedSubMesh );
	}
	ImGui::EndDisabled();
}

void ModelEditor::DrawFaceOperations( const std::vector<std::pair<int, ElementSelection>>& elementMeshes )
{
	DrawFlatAngle();
	if( ToolButton( "Merge flat neighbors", "Joins the selected faces with the neighbors that lie flat against them into convex polygons, like Blender's Limited Dissolve. Not across UV seams, mirrored textures or materials. Joined faces are smoothed again with the Auto Smooth angle" ) )
	{
		ApplyToEachMesh( [this] { MergeFlatFacesInMesh(); } );
	}

	bool bAnyPolygon = false;
	for( const auto& [bone, elements] : elementMeshes )
	{
		for( const u32 face : elements.faces )
		{
			bAnyPolygon = bAnyPolygon || m_Model.GetBoneGeometry( bone )->polygons[face].vertexCount > 3;
		}
	}
	ImGui::BeginDisabled( !bAnyPolygon );
	if( ToolButton( "Triangulate", "Cuts the selected faces into triangles, like Blender's Triangulate Faces, the same way drawing already does, so nothing on screen moves" ) )
	{
		ApplyToEachMesh( [this] { TriangulateInMesh(); } );
	}
	ImGui::EndDisabled();
}

void ModelEditor::DrawFlatAngle()
{
	Inspector::EditSlider( "Flat angle", m_FlatAngle, 0.0f, 45.0f, "%.1f deg" );
	ShowTooltip( "How much neighboring faces may bend and still count as flat, for merging them" );
}

void ModelEditor::MergeFlatFacesInMesh()
{
	const std::vector<u32> faces = m_SelectedFaces;
	if( faces.empty() )
		return;

	std::vector<u32> joined;
	ApplyGeometryEdit( "Merge Flat Faces", m_SelectedBone, [this, &faces, &joined]( PolygonMesh& mesh ) { return ModelOperations::MergeFlatFaces( mesh, m_FlatAngle, m_AutoSmoothAngle, faces, &joined ) > 0; } );
	if( !joined.empty() )
	{
		m_SelectedFaces = joined;
		std::sort( m_SelectedFaces.begin(), m_SelectedFaces.end() );
	}
}

void ModelEditor::TriangulateInMesh()
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	std::vector<u32>   pieces;
	for( const u32 face : m_SelectedFaces )
	{
		if( geometry != nullptr && geometry->polygons[face].vertexCount > 3 )
		{
			pieces.push_back( geometry->polygons[face].vertexCount - 2 );
		}
	}
	const std::vector<u32> faces = m_SelectedFaces;
	std::vector<u32>       firstTriangles;
	if( pieces.empty() || !ApplyGeometryEdit( "Triangulate", m_SelectedBone, [&faces, &firstTriangles]( PolygonMesh& mesh ) { return ModelOperations::Triangulate( mesh, faces, &firstTriangles ) > 0; } ) || firstTriangles.size() != pieces.size() )
		return;

	m_SelectedFaces.clear();
	for( u64 i = 0; i < firstTriangles.size(); ++i )
	{
		for( u32 piece = 0; piece < pieces[i]; ++piece )
		{
			m_SelectedFaces.push_back( firstTriangles[i] + piece );
		}
	}
}

void ModelEditor::DrawSmoothingOperations()
{
	// Note: For a part whose normals are wrong in the file while the others are right
	Inspector::EditSlider( "Smooth angle", m_AutoSmoothAngle, 0.0f, 180.0f, "%.0f deg" );
	ShowTooltip( "Faces meeting at up to this angle look smooth, sharper edges stay hard. 0 gives flat faces, 180 smooths everything. Shared with the Asset tab and the edits that smooth again" );
	if( ToolButton( "Auto Smooth", m_SelectedSubMesh < 0 ? "Works out this mesh's normals from its faces with the smooth angle, replacing the ones it has, like Blender's Auto Smooth" : "Works out this sub-mesh's normals from its faces with the smooth angle, replacing the ones it has, like Blender's Auto Smooth" ) )
	{
		const float            angle    = m_AutoSmoothAngle;
		const std::vector<u32> polygons = ModelSelection::GetMeshPolygons( *GetSelectedGeometry(), m_SelectedSubMesh );
		ApplyGeometryEdit( "Auto Smooth", m_SelectedBone, [angle, &polygons]( PolygonMesh& mesh ) {
			ModelOperations::AutoSmooth( mesh, angle, polygons );
			return !polygons.empty();
		} );
	}

	// Note: Faces can only join others of the same mesh and material, so this only changes the selected part
	ImGui::Separator();
	DrawFlatAngle();
	if( ToolButton( "Merge flat faces", m_SelectedSubMesh < 0 ? "Joins this mesh's neighboring faces that lie flat against each other into convex polygons, like Blender's Limited Dissolve. Not across UV seams, mirrored textures or materials. Joined faces are smoothed again with the smooth angle" : "Joins this sub-mesh's neighboring faces that lie flat against each other into convex polygons, like Blender's Limited Dissolve. Not across UV seams or mirrored textures. Joined faces are smoothed again with the smooth angle" ) )
	{
		const float            flatAngle      = m_FlatAngle;
		const float            smoothingAngle = m_AutoSmoothAngle;
		const std::vector<u32> polygons       = ModelSelection::GetMeshPolygons( *GetSelectedGeometry(), m_SelectedSubMesh );
		ApplyGeometryEdit( "Merge Flat Faces", m_SelectedBone, [flatAngle, smoothingAngle, &polygons]( PolygonMesh& mesh ) { return !polygons.empty() && ModelOperations::MergeFlatFaces( mesh, flatAngle, smoothingAngle, polygons ) > 0; } );
	}
}

void ModelEditor::DrawBoneOperations( int bone )
{
	const bool  bJoint   = m_Model.GetSource().bones[bone].bJoint;
	const bool  bHasMesh = m_Model.GetBoneMesh( bone ) >= 0;
	const char* label    = "Delete group";
	const char* tooltip  = "Removes the group, its children move up to its parent";
	if( bHasMesh )
	{
		label   = "Delete mesh";
		tooltip = "Removes the mesh's faces, and the vertices only they used";
	}
	else if( bJoint )
	{
		label   = "Delete bone";
		tooltip = "Removes the bone, its children move up to its parent. The vertices it moved keep their other bones, their weights scaled back to a whole, and its animation goes";
	}
	if( ToolButton( label, tooltip ) )
	{
		DeleteBone( bone );
		return;
	}

	if( bJoint )
	{
		bool bDeform = m_Model.GetSource().bones[bone].Editor_bDeform;
		if( ImGui::Checkbox( "Deform", &bDeform ) )
		{
			ApplyEdit( bDeform ? "Deform Bone" : "Don't Deform Bone", [bone, bDeform]( EditableModelSource& edited ) {
				edited.bones[bone].Editor_bDeform = bDeform;
				return true;
			} );
		}
		ShowTooltip( "Like Blender's Deform: off leaves the bone out of Automatic Weights, like a root under the feet that only carries the rest. Weights it already has stay" );

		// Note: Without a file yet, every bone goes to the skeleton
		bool bInSkeleton = !m_Model.GetSource().bones[bone].Editor_bExtra;
		if( m_Model.HasSkeletonFile() )
		{
			ImGui::BeginDisabled( m_Model.IsSkeletonLocked() );
			if( ImGui::Checkbox( "In skeleton", &bInSkeleton ) )
			{
				ApplyEdit( bInSkeleton ? "Add to Skeleton" : "Take out of Skeleton", [bone, bInSkeleton]( EditableModelSource& edited ) {
					edited.bones[bone].Editor_bExtra = !bInSkeleton;
					return true;
				} );
			}
			ImGui::EndDisabled();
			ShowTooltip( "Whether the bone is in the .skel, so the clips can move it and the other models need it too. One that isn't is only of this model, and follows the bone above it. Turn on Edit skeleton in the Model panel to change it" );
		}
	}

	// Note: Bones can only be added at rest, where the skeleton is shown as it was bound
	if( !bHasMesh )
	{
		ImGui::BeginDisabled( m_AnimationPanel.IsClipShown() );
		if( ToolButton( "Add child bone", "Adds a bone under this one, carrying on the way it points, and selects it. Pick Rest in the Asset tab to add bones" ) )
		{
			AddBoneUnder( static_cast<u32>( bone ) );
		}
		ImGui::EndDisabled();
	}
}

void ModelEditor::AddBoneUnder( u32 parent, const Vec3& rootPosition )
{
	const ModelSource& source      = m_Model.GetSource();
	Matrix44           modelMatrix = MakeTranslation( rootPosition );
	if( parent < source.GetBoneCount() )
	{
		// Note: Goes on in the direction of the parent bone for the same length, or a tenth of a meter along the parent's Y
		modelMatrix        = m_AnimationPanel.GetPosedObjectMatrix( parent );
		const Vec3 joint   = Vec3( modelMatrix.col[3] );
		const u32  grandpa = source.skeleton.bones[parent].parent;
		const Vec3 parentY = Vec3( modelMatrix.col[1] );
		Vec3       along   = NormalizeSafe( parentY, Vec3::V_Up ) * Scalar( 0.1f );
		if( grandpa < source.GetBoneCount() && source.bones[grandpa].bJoint )
		{
			const Vec3 fromGrandpa = joint - Vec3( m_AnimationPanel.GetPosedObjectMatrix( grandpa ).col[3] );
			along                  = fromGrandpa.LengthSq() > eps_12 ? fromGrandpa : along;
		}
		modelMatrix.col[3] = Vec4( joint + along, 1.0f );
	}

	u32 added = ModelSource::kNoIndex;
	if( ApplyEdit( "Add Bone", [parent, &modelMatrix, &added]( ModelSource& edited ) {
		    added = ModelOperations::AddBone( edited, parent, modelMatrix );
		    return added != ModelSource::kNoIndex;
	    } ) )
	{
		SelectOnly( static_cast<int>( m_Model.GetNewBone( added ) ) );
		m_bRevealSelection = true;
	}
}

void ModelEditor::DrawAddMenuItems( const Vec3& position, const std::vector<Vec3>& face )
{
	// Note: The shapes are added with Blender's default sizes, which the Inspector can change
	struct ShapeItem
	{
		const char*    label;
		PrimitiveShape shape;
		const char*    tooltip;
	};
	const ShapeItem items[] = {
	    { "Cube", PrimitiveShape::Cube, "A cube of six quads, each face with the whole texture" },
	    { "UV Sphere", PrimitiveShape::UVSphere, "A sphere of quads with a triangle fan at each pole, smooth, like Blender's UV Sphere" },
	    { "Cylinder", PrimitiveShape::Cylinder, "A cylinder of smooth quad sides with a flat cap at each end" },
	    { "Capsule", PrimitiveShape::Capsule, "A cylinder with round ends, which can have different sizes" },
	};
	for( const ShapeItem& item : items )
	{
		if( ImGui::MenuItem( item.label ) )
		{
			AddPrimitive( item.shape, position, face );
		}
		ShowTooltip( item.tooltip );
	}

	ImGui::Separator();
	if( ImGui::MenuItem( "Bone" ) )
	{
		AddBoneUnder( ModelSource::kNoIndex, position );
		m_bDrawSkeleton = true;
	}
	ShowTooltip( "A root bone, a reference frame to extrude bones from" );
}

void ModelEditor::OnViewportContextClicked( Vec2 pixel, Vec2 screen )
{
	m_bContextMenuRequested = true;
	m_ContextScreen         = screen;
	m_ContextPosition       = GetAddPosition( pixel );
	FindContextFace( pixel );
}

void ModelEditor::FindContextFace( Vec2 pixel )
{
	// Note: The nearest triangle at that pixel. Hidden meshes hide nothing
	BoundingBox2D area;
	area.Add( Vec2( floorf( pixel.x ), floorf( pixel.y ) ) );
	area.Add( Vec2( floorf( pixel.x ) + 1.0f, floorf( pixel.y ) + 1.0f ) );
	const std::vector<u32>      seen    = BuildViewDepthMap( area ).GetSeenTriangles();
	const ModelSource::Lookups& lookups = m_Model.GetLookups();
	m_ContextMesh                       = -1;
	if( !seen.empty() && seen[0] < lookups.triangleToPolygon.size() && !m_Model.GetSource().meshStates[lookups.triangleToMesh[seen[0]]].bHidden )
	{
		m_ContextMesh    = static_cast<int>( lookups.triangleToMesh[seen[0]] );
		m_ContextPolygon = lookups.triangleToPolygon[seen[0]];
	}
}

std::vector<Vec3> ModelEditor::GetContextFaceCorners() const
{
	const EditableModelSource& source = m_Model.GetSource();
	if( m_ContextMesh < 0 || m_ContextMesh >= static_cast<int>( source.meshes.size() ) )
		return {};

	const PolygonMesh& mesh = source.meshes[m_ContextMesh].geometry;
	if( m_ContextPolygon >= mesh.polygons.size() )
		return {};

	const Matrix44    matrix  = source.GetMeshMatrix( static_cast<u32>( m_ContextMesh ) );
	const Polygon&    polygon = mesh.polygons[m_ContextPolygon];
	std::vector<Vec3> corners;
	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		corners.push_back( TransformPoint( matrix, mesh.positions[mesh.vertices[polygon.firstVertex + i].position] ) );
	}
	return corners;
}

void ModelEditor::DrawContextFace( const Matrix44& transform )
{
	// Note: Drawn over the model in orange, next to the blue of the selection
	const std::vector<Vec3> corners = GetContextFaceCorners();
	const Color             outline = ToColor( kColorOrange );
	for( u64 i = 0; i < corners.size(); ++i )
	{
		const Vec3 from = TransformPoint( transform, corners[i] );
		const Vec3 to   = TransformPoint( transform, corners[( i + 1 ) % corners.size()] );
		debugDraw::DrawLine( from, to, outline, false );
		if( i >= 1 && i + 1 < corners.size() )
		{
			debugDraw::DrawTriangle( TransformPoint( transform, corners[0] ), from, to, outline.WithAlpha( 0.25f ), false );
		}
	}
}

Vec3 ModelEditor::GetAddPosition( Vec2 pixel ) const
{
	const RenderCamera* camera  = App::GetRenderer().GetCamera();
	const Matrix44      pending = GetMatrix44FromScaledTransform( GetPendingTransform() );
	Vec3                origin;
	Vec3                direction;
	if( camera == nullptr || !pending.IsInvertible() || !GetModelProjection( Matrix44() ).GetPixelRay( pixel, origin, direction ) )
		return Vec3::V_Zero;

	// Note: The third row of the view matrix is the back of the camera. The normal of the plane is the axis closest to it
	const Matrix44& view    = camera->GetViewMatrix();
	const Vec3      forward = Vec3( view.Get( 0, 2 ), view.Get( 1, 2 ), view.Get( 2, 2 ) );
	int             axis    = 0;
	for( int i = 1; i < 3; ++i )
	{
		if( fabsf( forward[i] ) > fabsf( forward[axis] ) )
		{
			axis = i;
		}
	}

	const float along = direction[axis];
	const float t     = fabsf( along ) > eps_6 ? -origin[axis] / along : -1.0f;
	if( t < 0.0f )
		return Vec3::V_Zero;

	return TransformPoint( Inverse( pending ), origin + direction * Scalar( t ) );
}

void ModelEditor::DrawParentMenuItems()
{
	if( ImGui::MenuItem( "Object (Keep Transform)", nullptr, false, CanParentToActive() ) )
	{
		ParentToActive();
	}
	ShowTooltip( "Puts the other selected meshes and bones under the active one, the last picked, keeping them where they are. A rigid part then follows its bone with no skin" );
	if( ImGui::MenuItem( "Bone, Rigid Skin", nullptr, false, CanSkinToActive() ) )
	{
		SkinToActive();
	}
	ShowTooltip( "Skins the other selected meshes to the active bone, every vertex all on it" );
	if( ImGui::BeginMenu( "With Automatic Weights", CanSetAutomaticWeights() ) )
	{
		ImGui::SetNextItemWidth( ImGui::GetFontSize() * 8.0f );
		ImGui::SliderFloat( "Blend", &m_WeightBlend, 0.0f, 0.5f, "%.2f", ImGuiSliderFlags_AlwaysClamp );
		ShowTooltip( "How far from each joint, as a share of the bone's length, the two bones there shade into each other, half and half on the joint. 0 gives each vertex to one bone, rigid like a robot's" );
		if( ImGui::MenuItem( "Skin" ) )
		{
			SetAutomaticWeights();
		}
		ImGui::EndMenu();
	}
	ShowTooltip( "Skins the selected meshes to the bone nearest each vertex, shading into the next bone near each joint, replacing their weights, like Blender's Automatic Weights. Bones that don't deform are left out. Fix them up with the Weights section in Edit mode" );
}

void ModelEditor::DrawContextMenu()
{

	constexpr const char* kContextPopup = "Viewport Menu";
	if( m_bContextMenuRequested )
	{
		m_bContextMenuRequested = false;
		ImGui::OpenPopup( kContextPopup );
		ImGui::SetNextWindowPos( ImVec2( m_ContextScreen.x, m_ContextScreen.y ) );
	}
	if( !ImGui::BeginPopup( kContextPopup ) )
	{
		m_ContextMesh = -1;
		return;
	}

	if( ImGui::BeginMenu( "Add" ) )
	{
		DrawAddMenuItems( m_ContextPosition, GetContextFaceCorners() );
		ImGui::EndMenu();
	}
	ShowTooltip( "A new mesh or bone where the click was, the first one at the origin. A shape sits on the face clicked, its up along the face, a cube taking a rectangle's width and depth and a cylinder or sphere a round face's radius and sides. Off the model it goes on the floor or the wall the view faces most" );

	if( ImGui::BeginMenu( "Pivot", m_Model.GetBoneMesh( m_SelectedBone ) >= 0 ) )
	{
		DrawPivotMenuItems();
		ImGui::EndMenu();
	}
	ShowTooltip( "Where the active mesh turns and scales around, its own transform's origin" );

	if( m_EditorMode == EditorMode::Object )
	{
		ImGui::Separator();
		const bool bJoint = m_SelectedBone >= 0 && m_Model.GetSource().bones[m_SelectedBone].bJoint;
		if( ImGui::MenuItem( "Extrude Bone", nullptr, false, bJoint ) )
		{
			ExtrudeBone();
		}
		ShowTooltip( "Adds a child bone past the selected one and selects it, with the gizmo on Translate to place it, like Blender's Extrude" );
		if( ImGui::BeginMenu( "Parent" ) )
		{
			DrawParentMenuItems();
			ImGui::EndMenu();
		}
		if( ImGui::MenuItem( "Clear Parent", nullptr, false, CanClearParent() ) )
		{
			ClearParent();
		}
		ShowTooltip( "Takes the selected meshes and bones out of their parents, keeping them where they are" );
		if( ImGui::MenuItem( "Join", nullptr, false, CanJoin() ) )
		{
			JoinSelection( false );
		}
		ShowTooltip( "Moves the other selected meshes into the active one, the last picked, where they are, like Blender's Join" );
		if( ImGui::MenuItem( "Join and Weld", nullptr, false, CanJoin() ) )
		{
			JoinSelection( true );
		}
		ShowTooltip( "Joins them, then merges the vertices they share within Merge distance and takes out the faces left doubled on them, so a cylinder added on another's top becomes one closed shape" );
		if( ImGui::MenuItem( "Symmetrize Bones" ) )
		{
			SymmetrizeBones();
		}
		ShowTooltip( "Mirrors the selected bones named for a side, like Arm.L or LeftArm, onto the other side across X, adding the missing ones, like Blender's Symmetrize. With no bone selected, all of them" );
	}

	if( m_EditorMode == EditorMode::Edit )
	{
		ImGui::Separator();
		const std::vector<std::pair<int, ElementSelection>> elementMeshes = GetElementMeshes();
		const bool                                          bFaces        = std::any_of( elementMeshes.begin(), elementMeshes.end(), []( const auto& entry ) { return !entry.second.faces.empty(); } );
		const bool                                          bPositions    = std::any_of( elementMeshes.begin(), elementMeshes.end(), [this]( const auto& entry ) { return GetElementPositions( entry.first, entry.second ).size() >= 2; } );
		if( ImGui::MenuItem( "Extrude Faces", nullptr, false, bFaces ) )
		{
			ExtrudeSelection( false );
		}
		ShowTooltip( "Pulls the selected faces out as one piece, with new faces along its border, like Blender's Extrude Region. Move them with the gizmo" );
		if( ImGui::MenuItem( "Extrude Individual Faces", nullptr, false, bFaces ) )
		{
			ExtrudeSelection( true );
		}
		ShowTooltip( "Pulls each selected face out on its own, with new faces along all its sides" );
		if( ImGui::BeginMenu( "Subdivide", bFaces ) )
		{
			int cuts = static_cast<int>( m_SubdivideCuts );
			ImGui::SetNextItemWidth( ImGui::GetFontSize() * 8.0f );
			if( ImGui::SliderInt( "Cuts", &cuts, 1, 16 ) )
			{
				m_SubdivideCuts = static_cast<u32>( Max( cuts, 1 ) );
			}
			ShowTooltip( "How many loops to cut, each face becoming one band more" );
			const char* axes[] = { "Auto", "X", "Y", "Z" };
			int         axis   = static_cast<int>( m_SubdivideAxis );
			ImGui::SetNextItemWidth( ImGui::GetFontSize() * 8.0f );
			if( ImGui::Combo( "Axis", &axis, axes, IM_ARRAYSIZE( axes ) ) )
			{
				m_SubdivideAxis = static_cast<ModelOperations::CutAxis>( axis );
			}
			ShowTooltip( "The direction the bands stack along. Auto cuts each face's longer sides, the more upright ones when even, and carries the cut on round the selected faces like a loop" );
			if( ImGui::MenuItem( "Cut" ) )
			{
				SubdivideSelection();
			}
			ImGui::EndMenu();
		}
		ShowTooltip( "Cuts the selected quads into even bands, like Blender's Loop Cut, leaving them selected. The faces around get the new vertices on their sides. Scale a middle loop to make its band wider" );
		if( ImGui::MenuItem( "Merge at Center", nullptr, false, bPositions ) )
		{
			MergeSelection( false );
		}
		ShowTooltip( "Joins the selected vertices into one at their middle, like Blender's Merge at Center. Faces left with under three corners go" );
		if( ImGui::MenuItem( "Merge Collapse", nullptr, false, bPositions ) )
		{
			MergeSelection( true );
		}
		ShowTooltip( "Joins each group of selected vertices an edge links into one at its middle, like Blender's Collapse" );
		if( ImGui::MenuItem( "Weld", nullptr, false, bPositions ) )
		{
			WeldSelection();
		}
		ShowTooltip( "Joins the selected vertices on the same spot, within the Asset tab's merge distance, like Blender's Merge by Distance, then takes out the faces left doubled on them, like the caps between stacked cylinders" );

		const ModelSource& source  = m_Model.GetSource();
		const bool         bJoints = ModelOperations::HasJoints( source );
		if( ImGui::BeginMenu( "Bind to Bone", bJoints && ( GetSelectedGeometry() != nullptr || !elementMeshes.empty() ) ) )
		{
			for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
			{
				if( source.bones[bone].bJoint && ImGui::MenuItem( Inspector::GetBoneLabel( source.skeleton, bone ).c_str() ) )
				{
					BindSelectionToBone( bone );
				}
			}
			ImGui::EndMenu();
		}
		ShowTooltip( "Gives the selected vertices, or the whole mesh or sub-mesh with none selected, all their weight on one bone, so they follow it rigidly" );
	}

	ImGui::Separator();
	if( ImGui::MenuItem( "Delete", "Delete", false, CanDeleteSelection() ) )
	{
		DeleteSelection();
	}
	ShowTooltip( m_EditorMode == EditorMode::Edit ? "Removes the selected faces, or the faces along the selected edges or around the selected vertices, like Blender's Delete" : "Removes the selected meshes and bones, a bone's children move up to its parent" );
	ImGui::EndPopup();
}

bool ModelEditor::CanDeleteSelection() const
{
	if( m_ColliderPanel.HasSelectedCorner() )
		return true;

	if( m_EditorMode == EditorMode::Object )
		return m_SelectedBone >= 0;

	return HasElementSelection() || ( GetSelectedGeometry() != nullptr && m_SelectedSubMesh >= 0 );
}

void ModelEditor::DeleteSelection()
{
	if( !CanDeleteSelection() )
		return;

	if( m_ColliderPanel.HasSelectedCorner() )
	{
		m_ColliderPanel.DeleteSelectedCorner();
		return;
	}

	// Note: Deletes from the highest index, so the other indices don't change
	if( m_EditorMode == EditorMode::Object )
	{
		std::vector<int> bones( m_OtherSelectedBones );
		bones.push_back( m_SelectedBone );
		std::sort( bones.begin(), bones.end() );
		std::reverse( bones.begin(), bones.end() );
		if( bones.size() == 1 )
		{
			DeleteBone( bones[0] );
			return;
		}
		if( !ApplyEdit( "Delete Selected", [&bones]( EditableModelSource& source ) {
			    bool bDeleted = false;
			    for( const int bone : bones )
			    {
				    bDeleted |= source.DeleteBone( static_cast<u32>( bone ) );
			    }
			    return bDeleted;
		    } ) )
			return;

		SelectBone( -1 );
		m_SelectedSubMesh = -1;
		m_BoneNameIndex   = -1;
		ClearElementSelection();
		return;
	}

	// Note: In every mesh with selected elements. When nothing is selected in them, deletes the faces of the selected sub-mesh
	ApplyToEachMesh( [this] {
		const PolygonMesh* geometry = GetSelectedGeometry();
		if( geometry == nullptr || ( !HasElementSelection() && m_SelectedSubMesh < 0 ) )
			return;

		const std::vector<u32>         vertices = m_SelectedVertices;
		const std::vector<PolygonEdge> edges    = m_SelectedEdges;
		const std::vector<u32>         faces    = HasElementSelection() ? m_SelectedFaces : ModelSelection::GetMeshPolygons( *geometry, m_SelectedSubMesh );
		const char*                    label    = "Delete Faces";
		if( !vertices.empty() )
		{
			label = "Delete Vertices";
		}
		else if( !edges.empty() )
		{
			label = "Delete Edges";
		}
		if( !ApplyGeometryEdit( label, m_SelectedBone, [&vertices, &edges, &faces]( PolygonMesh& mesh ) {
			    if( !vertices.empty() )
				    return ModelOperations::DeleteVertices( mesh, vertices );
			    if( !edges.empty() )
				    return ModelOperations::DeleteEdges( mesh, edges );
			    return ModelOperations::DeleteFaces( mesh, faces );
		    } ) )
			return;

		m_SelectedSubMesh = -1;
		ClearElementSelection();
	} );
}

void ModelEditor::MergeSelection( bool bCollapse )
{
	if( m_EditorMode != EditorMode::Edit )
		return;

	// Note: Merges in each mesh on its own. The indices of the positions change, so nothing stays selected
	ApplyToEachMesh( [this, bCollapse] {
		const std::vector<u32> positions = HasElementSelection() ? GetSelectedPositions() : std::vector<u32>();
		const float            angle     = m_AutoSmoothAngle;
		if( positions.size() >= 2 && ApplyGeometryEdit( bCollapse ? "Merge Collapse" : "Merge at Center", m_SelectedBone, [&positions, bCollapse, angle]( PolygonMesh& mesh ) { return ModelOperations::MergeVertices( mesh, positions, bCollapse, angle ); } ) )
		{
			ClearElementSelection();
		}
	} );
}

void ModelEditor::WeldSelection()
{
	if( m_EditorMode != EditorMode::Edit )
		return;

	// Note: Merges in each mesh on its own. Nothing stays selected, like in MergeSelection
	const float distance = m_MergeDistance;
	const float angle    = m_AutoSmoothAngle;
	u64         merged   = 0;
	u64         doubled  = 0;
	ApplyToEachMesh( [&] {
		const std::vector<u32> positions = HasElementSelection() ? GetSelectedPositions() : std::vector<u32>();
		if( positions.size() >= 2 && ApplyGeometryEdit( "Weld", m_SelectedBone, [&]( PolygonMesh& mesh ) {
			    const u64 meshMerged = ModelOperations::MergeByDistance( mesh, distance, angle, positions );
			    merged += meshMerged;
			    doubled += meshMerged > 0 ? ModelOperations::RemoveDoubledFaces( mesh ) : 0;
			    return meshMerged > 0;
		    } ) )
		{
			ClearElementSelection();
		}
	} );

	if( merged == 0 )
	{
		GAIA_WARN( "Model Editor: nothing welded, no two selected vertices are within the merge distance" );
	}
	else
	{
		GAIA_INFO( "Model Editor: welded {} vertices and took out {} doubled faces", merged, doubled );
	}
}

void ModelEditor::ExtrudeSelection( bool bIndividual )
{
	if( m_EditorMode != EditorMode::Edit )
		return;

	// Note: The indices of the faces don't change, so they stay selected for the gizmo to move them
	bool bExtruded = false;
	ApplyToEachMesh( [this, bIndividual, &bExtruded] {
		const std::vector<u32> faces = m_SelectedFaces;
		const float            angle = m_AutoSmoothAngle;
		std::vector<u32>       moved;
		bExtruded |= !faces.empty() && ApplyGeometryEdit( bIndividual ? "Extrude Individual Faces" : "Extrude Faces", m_SelectedBone, [&faces, bIndividual, angle, &moved]( PolygonMesh& mesh ) { return ModelOperations::ExtrudeFaces( mesh, faces, bIndividual, angle, moved ); } );
	} );
	if( bExtruded && GetGizmo().GetMode() == GizmoMode::Selection )
	{
		GetGizmo().SetMode( GizmoMode::Translate );
	}
}

void ModelEditor::SubdivideSelection()
{
	if( m_EditorMode != EditorMode::Edit )
		return;

	ApplyToEachMesh( [this] {
		const std::vector<u32>         faces = m_SelectedFaces;
		const u32                      cuts  = m_SubdivideCuts;
		const ModelOperations::CutAxis axis  = m_SubdivideAxis;
		const float                    angle = m_AutoSmoothAngle;
		std::vector<u32>               bands;
		if( !faces.empty() && ApplyGeometryEdit( "Subdivide", m_SelectedBone, [&]( PolygonMesh& mesh ) { return ModelOperations::SubdivideFaces( mesh, faces, cuts, axis, angle, bands ); } ) )
		{
			m_SelectedFaces = bands;
		}
	} );
	ClampSelection();
}

void ModelEditor::ExtrudeBone()
{
	const ModelSource& source = m_Model.GetSource();
	if( m_EditorMode != EditorMode::Object || m_SelectedBone < 0 || !source.bones[m_SelectedBone].bJoint )
		return;

	const int extruded = m_SelectedBone;
	AddBoneUnder( static_cast<u32>( extruded ) );
	if( m_SelectedBone == extruded )
		return;

	m_bDrawSkeleton = true;
	if( GetGizmo().GetMode() == GizmoMode::Selection )
	{
		GetGizmo().SetMode( GizmoMode::Translate );
	}
}

bool ModelEditor::CanMovePivot() const
{
	// Note: Not while a clip is shown, as the bone isn't at rest
	const int meshIndex = m_Model.GetBoneMesh( m_SelectedBone );
	if( meshIndex < 0 || m_OtherSelectedBones.size() > 0 || m_AnimationPanel.IsClipShown() )
		return false;

	const ModelSource& source = m_Model.GetSource();
	return source.meshes[meshIndex].skin.IsEmpty() && !source.bones[m_SelectedBone].bBound;
}

void ModelEditor::SetPivot( const char* label, const std::function<Matrix44( const ModelSource&, u32 )>& getPivot )
{
	if( !CanMovePivot() )
		return;

	const u32 meshIndex = static_cast<u32>( m_Model.GetBoneMesh( m_SelectedBone ) );
	ApplyEdit( label, [meshIndex, &getPivot]( EditableModelSource& source ) {
		const Matrix44 pivot = getPivot( source, meshIndex );
		if( IsClose( pivot, source.GetMeshMatrix( meshIndex ), 1e-6f ) || !ModelOperations::SetMeshPivot( source, meshIndex, pivot ) )
			return false;

		source.MakeEditable( meshIndex );
		return true;
	} );
}

void ModelEditor::PivotToSelection()
{
	// Note: The middle of the selected vertices of the active mesh, in the model's space
	const PolygonMesh* geometry  = GetSelectedGeometry();
	std::vector<u32>   positions = GetSelectedPositions();
	if( geometry == nullptr || positions.empty() )
		return;

	std::vector<Vec3> points;
	for( const u32 position : positions )
	{
		points.push_back( geometry->positions[position] );
	}
	const Vec3 center = GetCentroid( points );
	SetPivot( "Pivot to Selection", [center]( const ModelSource& source, u32 meshIndex ) {
		const Matrix44 matrix = source.GetMeshMatrix( meshIndex );
		return MakeTranslation( TransformPoint( matrix, center ) - Vec3( matrix.col[3] ) ) * matrix;
	} );
}

void ModelEditor::DrawPivotMenuItems()
{
	const bool bCan = CanMovePivot();
	if( ImGui::MenuItem( "Affect Pivot Only", nullptr, m_bAffectPivotOnly ) )
	{
		m_bAffectPivotOnly = !m_bAffectPivotOnly;
	}
	ShowTooltip( "Like 3ds Max's, the gizmo moves and turns the mesh's pivot, where it turns and scales around, leaving the mesh and what is under it where they are" );
	if( ImGui::MenuItem( "Pivot to Center", nullptr, false, bCan ) )
	{
		SetPivot( "Pivot to Center", []( const ModelSource& source, u32 meshIndex ) { return ModelOperations::GetGeometryPivot( source, meshIndex, false ); } );
	}
	ShowTooltip( "Puts the pivot at the middle of the mesh, keeping how it is turned" );
	if( ImGui::MenuItem( "Pivot to Bottom", nullptr, false, bCan ) )
	{
		SetPivot( "Pivot to Bottom", []( const ModelSource& source, u32 meshIndex ) { return ModelOperations::GetGeometryPivot( source, meshIndex, true ); } );
	}
	ShowTooltip( "Puts the pivot at the middle of the mesh's bottom, along its own up, to turn it from there" );
	if( m_EditorMode == EditorMode::Edit && ImGui::MenuItem( "Pivot to Selection", nullptr, false, bCan && !GetSelectedPositions().empty() ) )
	{
		PivotToSelection();
	}
	ShowTooltip( "Puts the pivot at the middle of the active mesh's selected vertices, like the center of a sphere on top" );
}

bool ModelEditor::IsOtherMeshSelected() const
{
	for( const int bone : m_OtherSelectedBones )
	{
		if( m_Model.GetBoneMesh( bone ) >= 0 )
			return true;
	}
	return false;
}

bool ModelEditor::CanJoin() const
{
	return m_EditorMode == EditorMode::Object && m_Model.GetBoneMesh( m_SelectedBone ) >= 0 && IsOtherMeshSelected();
}

void ModelEditor::JoinSelection( bool bWeld )
{
	if( !CanJoin() )
		return;

	const u32        target = static_cast<u32>( m_Model.GetBoneMesh( m_SelectedBone ) );
	std::vector<u32> sources;
	for( const int bone : m_OtherSelectedBones )
	{
		const int meshIndex = m_Model.GetBoneMesh( bone );
		if( meshIndex >= 0 )
		{
			sources.push_back( static_cast<u32>( meshIndex ) );
		}
	}

	const float distance = m_MergeDistance;
	const float angle    = m_AutoSmoothAngle;
	u32         joined   = ModelSource::kNoIndex;
	u64         merged   = 0;
	u64         doubled  = 0;
	if( !ApplyEdit( bWeld ? "Join and Weld" : "Join", [&]( EditableModelSource& source ) {
		    joined = source.JoinMeshes( target, sources );
		    if( joined == ModelSource::kNoIndex )
			    return false;

		    if( bWeld )
		    {
			    PolygonMesh& geometry = source.meshes[joined].geometry;
			    merged                = ModelOperations::MergeByDistance( geometry, distance, angle );
			    doubled               = ModelOperations::RemoveDoubledFaces( geometry );
		    }
		    return true;
	    } ) )
		return;

	if( bWeld && merged == 0 )
	{
		GAIA_WARN( "Model Editor: nothing welded, the meshes share no vertices, so they are joined as separate pieces" );
	}
	else if( bWeld )
	{
		GAIA_INFO( "Model Editor: welded {} vertices and took out {} doubled faces", merged, doubled );
	}

	SelectBone( static_cast<int>( m_Model.GetSource().meshes[joined].bone ) );
	m_SelectedSubMesh  = -1;
	m_bRevealSelection = true;
}

bool ModelEditor::CanParentToActive() const
{
	return m_EditorMode == EditorMode::Object && m_SelectedBone >= 0 && !m_OtherSelectedBones.empty();
}

void ModelEditor::ParentToActive()
{
	if( !CanParentToActive() )
		return;

	// Note: Bones above the active one are left out, as they can't be moved under it
	const u32              active   = static_cast<u32>( m_SelectedBone );
	const std::vector<int> children = m_OtherSelectedBones;
	ApplyEdit( "Parent", [active, &children]( ModelSource& source ) {
		bool bParented = false;
		for( const int child : children )
		{
			bParented |= ModelOperations::SetBoneParent( source, static_cast<u32>( child ), active );
		}
		return bParented;
	} );
}

bool ModelEditor::CanClearParent() const
{
	if( m_EditorMode != EditorMode::Object )
		return false;

	const ModelSource& source = m_Model.GetSource();
	auto               bHas   = [&source]( int bone ) { return bone >= 0 && source.skeleton.bones[bone].parent < source.GetBoneCount(); };
	return bHas( m_SelectedBone ) || std::any_of( m_OtherSelectedBones.begin(), m_OtherSelectedBones.end(), bHas );
}

void ModelEditor::ClearParent()
{
	if( !CanClearParent() )
		return;

	std::vector<int> bones( m_OtherSelectedBones );
	bones.push_back( m_SelectedBone );
	ApplyEdit( "Clear Parent", [&bones]( ModelSource& source ) {
		bool bCleared = false;
		for( const int bone : bones )
		{
			bCleared |= ModelOperations::SetBoneParent( source, static_cast<u32>( bone ), ModelSource::kNoIndex );
		}
		return bCleared;
	} );
}

bool ModelEditor::CanSkinToActive() const
{
	return CanParentToActive() && m_Model.GetSource().bones[m_SelectedBone].bJoint && IsOtherMeshSelected();
}

void ModelEditor::SkinToActive()
{
	if( !CanSkinToActive() )
		return;

	std::vector<int> meshes;
	for( const int bone : m_OtherSelectedBones )
	{
		if( m_Model.GetBoneMesh( bone ) >= 0 )
		{
			meshes.push_back( m_Model.GetBoneMesh( bone ) );
		}
	}
	const u32 active = static_cast<u32>( m_SelectedBone );
	ApplyEdit( "Skin to Bone", [active, &meshes]( EditableModelSource& source ) {
		bool bSkinned = false;
		for( const int meshIndex : meshes )
		{
			std::vector<u32> positions( source.meshes[meshIndex].geometry.positions.size() );
			for( u32 i = 0; i < positions.size(); ++i )
			{
				positions[i] = i;
			}
			if( ModelOperations::SetBoneWeight( source, static_cast<u32>( meshIndex ), positions, active, 1.0f ) )
			{
				source.MakeEditable( static_cast<u32>( meshIndex ) );
				bSkinned = true;
			}
		}
		return bSkinned;
	} );
}

bool ModelEditor::CanSetAutomaticWeights() const
{
	const bool bMesh = ( m_SelectedBone >= 0 && m_Model.GetBoneMesh( m_SelectedBone ) >= 0 ) || IsOtherMeshSelected();
	return m_EditorMode == EditorMode::Object && ModelOperations::HasJoints( m_Model.GetSource() ) && bMesh;
}

void ModelEditor::SetAutomaticWeights()
{
	if( !CanSetAutomaticWeights() )
		return;

	std::vector<int> meshes;
	for( const int bone : m_OtherSelectedBones )
	{
		if( m_Model.GetBoneMesh( bone ) >= 0 )
		{
			meshes.push_back( m_Model.GetBoneMesh( bone ) );
		}
	}
	if( m_Model.GetBoneMesh( m_SelectedBone ) >= 0 )
	{
		meshes.push_back( m_Model.GetBoneMesh( m_SelectedBone ) );
	}
	const float blend = m_WeightBlend;
	ApplyEdit( "Automatic Weights", [&meshes, blend]( EditableModelSource& source ) {
		bool bSkinned = false;
		for( const int meshIndex : meshes )
		{
			if( ModelOperations::SetAutomaticWeights( source, static_cast<u32>( meshIndex ), blend ) )
			{
				source.MakeEditable( static_cast<u32>( meshIndex ) );
				bSkinned = true;
			}
		}
		return bSkinned;
	} );
}

void ModelEditor::SymmetrizeBones()
{
	if( m_EditorMode != EditorMode::Object )
		return;

	// Note: The selected joints, or all of them when none is selected
	const ModelSource& source = m_Model.GetSource();
	std::vector<u32>   bones;
	for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
	{
		if( source.bones[bone].bJoint && IsBoneSelected( static_cast<int>( bone ) ) )
		{
			bones.push_back( bone );
		}
	}
	if( bones.empty() )
	{
		for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
		{
			bones.push_back( bone );
		}
	}
	if( ApplyEdit( "Symmetrize Bones", [&bones]( ModelSource& edited ) { return ModelOperations::SymmetrizeBones( edited, bones ) > 0; } ) )
	{
		m_bDrawSkeleton = true;
	}
}

void ModelEditor::BindSelectionToBone( u32 bone )
{
	if( m_EditorMode != EditorMode::Edit )
		return;

	ApplyToEachMesh( [this, bone] {
		const int              meshIndex = m_Model.GetBoneMesh( m_SelectedBone );
		const std::vector<u32> positions = GetSelectedPositions();
		if( meshIndex >= 0 && !positions.empty() )
		{
			ApplyEdit( "Bind to Bone", [meshIndex, &positions, bone]( EditableModelSource& source ) { return SetWeightOf( source, static_cast<u32>( meshIndex ), positions, bone, 1.0f ); } );
		}
	} );
}

void ModelEditor::AddPrimitive( PrimitiveShape shape, const Vec3& position, const std::vector<Vec3>& face )
{
	// Note: The first shape of an empty model goes to the origin, in the middle of the grid
	const bool          bWasEmpty  = m_Model.IsEmpty();
	PrimitiveParameters parameters = PrimitiveParameters::Make( shape );
	Matrix44            placement;
	if( !bWasEmpty && face.size() >= 3 )
	{
		placement = ModelOperations::PlaceOnFace( face, parameters );
	}
	else if( !bWasEmpty )
	{
		placement = MakeTranslation( position );
	}

	// Note: The mesh is called Sphere and not UV Sphere, like in Blender
	const char*       name  = shape == PrimitiveShape::UVSphere ? "Sphere" : PolygonPrimitives::GetName( shape );
	const std::string label = std::string( "Add " ) + name;
	u32               added = ModelSource::kNoIndex;
	if( !ApplyEdit( label, [name, &parameters, &placement, &added]( EditableModelSource& edited ) {
		    added = edited.AddMesh( name, PolygonPrimitives::Make( parameters ), placement, parameters );
		    return added != ModelSource::kNoIndex;
	    } ) )
		return;

	// Note: In Edit mode, the whole new mesh is selected and the mode doesn't change, like in Blender
	SelectOnly( static_cast<int>( m_Model.GetNewBone( added ) ) );
	m_bRevealSelection = true;
	if( m_EditorMode == EditorMode::Edit )
	{
		SelectAllInMesh();
	}
	if( bWasEmpty )
	{
		FrameModel();
	}
}

void ModelEditor::DrawWeightTools()
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	const ModelSource& source   = m_Model.GetSource();
	const bool         bBones   = ModelOperations::HasJoints( source );
	if( geometry == nullptr || !bBones )
		return;

	// Todo: Weights of elements in several meshes
	const std::vector<u32> positions = GetSelectedPositions();
	if( positions.empty() || !m_OtherElements.empty() )
		return;

	if( !BeginSection( "Weights" ) )
		return;

	const u32                meshIndex = static_cast<u32>( m_Model.GetBoneMesh( m_SelectedBone ) );
	const ModelSource::Skin& skin      = source.meshes[meshIndex].skin;
	std::vector<float>       totals( skin.bones.size(), 0.0f );
	for( const u32 position : positions )
	{
		for( const VertexWeight& weight : position < geometry->weights.size() ? geometry->weights[position] : std::vector<VertexWeight>() )
		{
			if( weight.bone < totals.size() )
			{
				totals[weight.bone] += weight.weight;
			}
		}
	}

	ShowWrappedNote( positions.size() == 1 ? "The bones moving the vertex. Changing one scales the others to make up the rest"
	                                       : "The bones moving the selected vertices, each weight their average. Changing one sets it on every vertex, the others scaled to make up the rest" );
	bool bAny = false;
	for( u32 skinBone = 0; skinBone < totals.size(); ++skinBone )
	{
		const u32 bone = skin.bones[skinBone].bone;
		if( totals[skinBone] <= 0.0f || bone >= source.GetBoneCount() )
			continue;

		bAny = true;
		ImGui::PushID( static_cast<int>( skinBone ) );
		float weight = totals[skinBone] / static_cast<float>( positions.size() );
		ImGui::SetNextItemWidth( ImGui::GetContentRegionAvail().x * 0.5f );
		if( ImGui::SliderFloat( "##weight", &weight, 0.0f, 1.0f, "%.3f", ImGuiSliderFlags_AlwaysClamp ) )
		{
			if( !m_Model.IsLiveEditing() )
			{
				m_Model.BeginLiveEdit( "Set Weight" );
			}
			m_Model.UpdateLiveEdit( [meshIndex, &positions, bone, weight]( EditableModelSource& edited ) { SetWeightOf( edited, meshIndex, positions, bone, weight ); } );
		}
		ImGui::SameLine();
		if( ImGui::SmallButton( "x" ) )
		{
			ApplyEdit( "Remove Weight", [meshIndex, &positions, bone]( EditableModelSource& edited ) { return SetWeightOf( edited, meshIndex, positions, bone, 0.0f ); } );
		}
		ShowTooltip( "Takes the bone off these vertices, the other bones make up the rest" );
		ImGui::SameLine();
		if( ImGui::Selectable( source.skeleton.bones[bone].name.c_str(), static_cast<int>( bone ) == m_WeightBone ) )
		{
			m_WeightBone = static_cast<int>( bone );
		}
		ShowTooltip( "Shows this bone in the weight view" );
		ImGui::PopID();
	}
	if( !bAny )
	{
		ImGui::TextDisabled( positions.size() == 1 ? "No bone moves it, it follows its mesh" : "No bone moves them, they follow their mesh" );
	}

	// Note: Like Assign in Blender
	ImGui::Separator();
	Inspector::EditSlider( "Weight", m_AssignWeight, 0.0f, 1.0f, "%.3f" );
	ShowTooltip( "What Assign gives the bone" );
	Inspector::PropertyLabel( "Assign to" );
	if( ImGui::BeginCombo( "##Assign to", "Pick a bone", ImGuiComboFlags_HeightLarge ) )
	{
		for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
		{
			if( !source.bones[bone].bJoint )
				continue;

			ImGui::PushID( static_cast<int>( bone ) );
			if( ImGui::Selectable( Inspector::GetBoneLabel( source.skeleton, bone ).c_str() ) )
			{
				const float weight = m_AssignWeight;
				ApplyEdit( "Assign Weight", [meshIndex, &positions, bone, weight]( EditableModelSource& edited ) { return SetWeightOf( edited, meshIndex, positions, bone, weight ); } );
				m_WeightBone = static_cast<int>( bone );
			}
			ImGui::PopID();
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "Gives the selected vertices that bone at the weight, the other bones scaled to make up the rest. The mesh gets a skin when it has none" );

	if( ToolButton( "Normalize", "Scales each selected vertex's weights to add up to 1" ) )
	{
		ApplyEdit( "Normalize Weights", [meshIndex, &positions]( EditableModelSource& edited ) {
			if( !ModelOperations::NormalizeWeights( edited, meshIndex, positions ) )
				return false;

			edited.MakeEditable( meshIndex );
			return true;
		} );
	}
}

void ModelEditor::DrawWeights( const Matrix44& transform )
{
	const ModelSource& source = m_Model.GetSource();
	if( m_WeightBone < 0 || m_WeightBone >= static_cast<int>( source.GetBoneCount() ) )
		return;

	// Note: The colors are drawn a thousandth of the model's size over the surface, so both don't flicker
	const float lift = m_Model.GetDrawData().GetBoundingVolume().GetRadius() * 0.001f;

	for( u32 meshIndex = 0; meshIndex < source.meshes.size(); ++meshIndex )
	{
		const ModelSource::Mesh& skinned = source.meshes[meshIndex];
		if( skinned.skin.IsEmpty() )
			continue;

		u32 bone = ModelSource::kNoIndex;
		for( u32 i = 0; i < skinned.skin.bones.size(); ++i )
		{
			bone = skinned.skin.bones[i].bone == static_cast<u32>( m_WeightBone ) ? i : bone;
		}

		// Note: Poses each vertex like the skinning does, with the matrix of each of its bones from where the mesh was bound. A vertex without
		// weights follows the bone of the mesh
		const PolygonMesh& mesh     = skinned.geometry;
		const Matrix44     matrix   = transform * source.GetMeshMatrix( meshIndex );
		const bool         bPosed   = !m_AnimationPanel.GetSkeleton().IsEmpty();
		auto               placedAt = [&]( u32 position ) {
			const Vec3& point = mesh.positions[position];
			if( !bPosed )
				return TransformPoint( matrix, point );

			const std::vector<VertexWeight>* weights = position < mesh.weights.size() ? &mesh.weights[position] : nullptr;
			if( weights == nullptr || weights->empty() )
				return TransformPoint( transform * m_AnimationPanel.GetPosedObjectMatrix( skinned.bone ), point );

			Vec3 placed = Vec3::V_Zero;
			for( const VertexWeight& entry : *weights )
			{
				const ModelSource::SkinBone& skinBone = skinned.skin.bones[entry.bone];
				placed += TransformPoint( transform * m_AnimationPanel.GetPosedObjectMatrix( skinBone.bone ) * skinBone.meshBindMatrix, point ) * Scalar( entry.weight );
			}
			return placed;
		};
		auto weightAt = [&]( u32 position ) {
			float weight = 0.0f;
			for( const VertexWeight& entry : position < mesh.weights.size() ? mesh.weights[position] : std::vector<VertexWeight>() )
			{
				weight += entry.bone == bone ? entry.weight : 0.0f;
			}
			return weight;
		};
		auto colorOf = []( float weight ) {
			const Color blue( 0.1f, 0.2f, 0.9f );
			const Color green( 0.1f, 0.85f, 0.2f );
			const Color red( 0.95f, 0.15f, 0.1f );
			const Color from = weight < 0.5f ? blue : green;
			const Color to   = weight < 0.5f ? green : red;
			const float t    = weight < 0.5f ? weight * 2.0f : weight * 2.0f - 1.0f;
			return Color( from.r + ( to.r - from.r ) * t, from.g + ( to.g - from.g ) * t, from.b + ( to.b - from.b ) * t, 0.75f );
		};

		for( const Polygon& polygon : mesh.polygons )
		{
			const u32  firstPosition = mesh.vertices[polygon.firstVertex].position;
			const Vec3 first         = placedAt( firstPosition );
			for( u32 i = 1; i + 1 < polygon.vertexCount; ++i )
			{
				const u32   b      = mesh.vertices[polygon.firstVertex + i].position;
				const u32   c      = mesh.vertices[polygon.firstVertex + i + 1].position;
				const float weight = ( weightAt( firstPosition ) + weightAt( b ) + weightAt( c ) ) / 3.0f;
				const Vec3  second = placedAt( b );
				const Vec3  third  = placedAt( c );
				const Vec3  normal = Cross( second - first, third - first );
				const Vec3  out    = NormalizeSafe( normal ) * Scalar( lift );
				debugDraw::DrawTriangle( first + out, second + out, third + out, colorOf( weight ) );
			}
		}
	}
}

void ModelEditor::DrawTransformTools()
{
	if( !BeginSection( "Transform" ) )
		return;

	if( MovesSelectedBone() )
	{
		DrawBoneTransformTools();
		return;
	}

	// Note: With nothing selected, these fields change the pending transform, which only changes the model when it is applied
	const u64         selectedCount = CountSelectedPositions();
	const bool        bSelection    = selectedCount > 0;
	const std::string note          = bSelection ? "Moves the " + std::to_string( selectedCount ) + " selected vertices around their center" : std::string( "Moves the whole model, Apply bakes it into the vertices" );
	ShowWrappedNote( note.c_str() );

	ScaledTransform transform;
	GetGizmoTarget( transform );
	if( !( transform.rotation == m_EulerSource ) )
	{
		m_EulerSource = transform.rotation;
		m_EulerAngles = GetEulerFromQuat( transform.rotation );
	}

	bool bChanged = Inspector::EditVec3( "Position", transform.position );
	ShowTooltip( bSelection ? "Where the selection's center is, moving it moves the selected vertices" : "Moves the model, only on screen until Apply" );
	if( Inspector::EditVec3( "Rotation", m_EulerAngles, 0.5f ) )
	{
		transform.rotation = GetQuatFromEuler( m_EulerAngles );
		m_EulerSource      = transform.rotation;
		bChanged           = true;
	}
	ShowTooltip( bSelection ? "Turns the selected vertices around their center, in degrees around X, Y and Z, back to 0 once let go" : "Turns the model, in degrees around X, Y and Z, only on screen until Apply" );
	bChanged |= Inspector::EditVec3( "Scale", transform.scale, 0.01f );
	ShowTooltip( bSelection ? "Scales the selected vertices around their center, back to 1 once let go" : "Scales the model along X, Y and Z, only on screen until Apply" );

	// Note: The changes of one field are one undo step, which ends when the field is released
	if( bChanged )
	{
		SetGizmoTarget( transform );
	}

	if( bSelection )
		return;

	const bool bPending = !transform.IsIdentity();
	ImGui::BeginDisabled( !bPending );
	if( ImGui::Button( "Apply" ) )
	{
		ApplyPendingTransform();
	}
	ShowTooltip( "Bakes the position, rotation and scale into the vertices, then sets them back to none" );
	ImGui::SameLine();
	if( ImGui::Button( "Reset" ) )
	{
		SetPendingTransform( ScaledTransform() );
	}
	ShowTooltip( "Drops the position, rotation and scale without changing the vertices" );
	ImGui::EndDisabled();
}

void ModelEditor::DrawBoneTransformTools()
{
	// Note: The transform in the parent, in the units of the file. A bound bone shows where it was bound
	const ModelSource& source       = m_Model.GetSource();
	const u32          bone         = static_cast<u32>( m_SelectedBone );
	const Matrix44     parentObject = m_AnimationPanel.GetPosedParentMatrix( bone );
	ScaledTransform    local        = m_AnimationPanel.GetPosedLocal( bone );
	const bool         bReadOnly    = m_AnimationPanel.IsClipShown() && !m_AnimationPanel.CanAutoKey( { bone } );

	if( IsTestPosing() )
	{
		ShowWrappedNote( "Posed for testing the weights, inside its parent. The rest pose doesn't change, Reset Pose in the Model panel puts it back" );
	}
	else if( m_AnimationPanel.IsClipShown() && !source.IsInSkeleton( bone ) )
	{
		ShowWrappedNote( "It isn't in the skeleton, so the clips don't move it. Pick Rest to move it" );
	}
	else if( m_AnimationPanel.IsClipShown() )
	{
		const std::string note = bReadOnly ? std::string( "Where it is in the clip's pose, inside its parent. Turn Auto Key on in the Timeline to key it, or pick Rest to move it" )
		                                   : "Where it is in the clip's pose, inside its parent. Changing it keys it at frame " + std::to_string( m_AnimationPanel.GetCurrentFrame() ) + ", Auto Key";
		ShowWrappedNote( note.c_str() );
	}
	else if( source.bones[bone].bBound )
	{
		ShowWrappedNote( "Where the bone was bound, inside its parent, in the file's units. Moving it moves its children and ties the skin to it where it now is, the mesh stays as it is" );
	}
	else
	{
		ShowWrappedNote( "Where it sits inside its parent, in the file's units, its children moving with it" );
	}

	if( !( local.rotation == m_EulerSource ) )
	{
		m_EulerSource = local.rotation;
		m_EulerAngles = GetEulerFromQuat( local.rotation );
	}

	ImGui::BeginDisabled( bReadOnly );
	const char* verb = nullptr;
	if( Inspector::EditVec3( "Position", local.position ) )
	{
		verb = "Move";
	}
	if( Inspector::EditVec3( "Rotation", m_EulerAngles, 0.5f ) )
	{
		local.rotation = GetQuatFromEuler( m_EulerAngles );
		m_EulerSource  = local.rotation;
		verb           = "Rotate";
	}
	ShowTooltip( "In degrees around X, Y and Z" );
	if( Inspector::EditVec3( "Scale", local.scale, 0.01f ) )
	{
		verb = "Scale";
	}
	ImGui::EndDisabled();

	// Note: The changes of one field are one undo step, which ends when the field is released
	if( verb != nullptr )
	{
		MoveBones( { static_cast<u32>( m_SelectedBone ) }, { parentObject * GetMatrix44FromScaledTransform( local ) }, verb );
	}

	// Note: The position in the drawn model, in meters
	const Vec3 world = TransformPoint( GetMatrix44FromScaledTransform( GetPendingTransform() ) * m_AnimationPanel.GetPosedObjectMatrix( bone ), Vec3::V_Zero );
	ImGui::TextDisabled( "In the model at %.3f, %.3f, %.3f m", world.x, world.y, world.z );
}

void ModelEditor::DrawAssetPanel()
{
	if( ImGui::Begin( kAssetWindow ) )
	{
		DrawAssetTools();
	}
	ImGui::End();
}

void ModelEditor::DrawColliderPanel()
{
	std::vector<std::string> selected;
	for( const ModelSource::Mesh& mesh : m_Model.GetSource().meshes )
	{
		if( IsBoneSelected( static_cast<int>( mesh.bone ) ) )
		{
			selected.push_back( mesh.name );
		}
	}
	std::vector<u32> bones;
	for( u32 bone = 0; bone < m_Model.GetSource().GetBoneCount(); ++bone )
	{
		if( IsBoneSelected( static_cast<int>( bone ) ) )
		{
			bones.push_back( bone );
		}
	}
	m_ColliderPanel.Draw( selected, bones );
}

std::optional<Vec3> ModelEditor::GetSurfacePoint( const PickResult& result, Vec2 pixel ) const
{
	const ModelDrawData& data    = m_Model.GetDrawData();
	const Matrix44       pending = GetMatrix44FromScaledTransform( GetPendingTransform() );
	const Entity*        entity  = FindPreviewEntity( m_ModelId );
	const auto*          preview = entity != nullptr ? entity->GetComponent<PreviewModelComponent>() : nullptr;
	Vec3                 origin;
	Vec3                 direction;
	if( preview == nullptr || result.renderable != static_cast<const Renderable*>( preview ) || result.triangle >= data.GetTriangleCount() || !GetModelProjection( pending ).GetPixelRay( pixel, origin, direction ) )
		return std::nullopt;

	RayHit         hit;
	const u32*     corners = &data.indices[static_cast<u64>( result.triangle ) * 3];
	const Triangle triangle( data.positions[corners[0]], data.positions[corners[1]], data.positions[corners[2]] );
	return Raycast( Ray( origin, direction ), triangle, hit ) ? std::optional<Vec3>( hit.point ) : std::nullopt;
}

void ModelEditor::DrawAssetTools()
{
	if( m_Model.IsEmpty() )
	{
		ImGui::TextDisabled( "No model" );
		return;
	}

	ShowWrappedNote( "The whole model, whatever is selected" );

	auto bake = [this]( std::string_view label, const ScaledTransform& preset ) {
		const Matrix44 matrix = GetMatrix44FromScaledTransform( preset );
		ApplyEdit( label, [&matrix]( EditableModelSource& source ) {
			source.Transform( matrix );
			return true;
		} );
	};

	ImGui::SeparatorText( "Pivot" );
	const BoundingBox boundingVolume = m_Model.GetDrawData().GetBoundingVolume();
	const Vec3        center         = boundingVolume.GetCenter();
	const float       buttonWidth    = ( ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x ) * 0.5f;

	if( ImGui::Button( "To center", ImVec2( buttonWidth, 0.0f ) ) )
	{
		bake( "Pivot to Center", ScaledTransform( -center, Quat(), Vec3::V_One ) );
	}
	ShowTooltip( "Moves the model so the center of its bounding volume sits at the origin" );
	ImGui::SameLine();
	if( ImGui::Button( "To base", ImVec2( buttonWidth, 0.0f ) ) )
	{
		bake( "Pivot to Base", ScaledTransform( Vec3( -center.x, -boundingVolume.min.y, -center.z ), Quat(), Vec3::V_One ) );
	}
	ShowTooltip( "Moves the model so it stands on the origin, centered in X and Z with its lowest point at Y 0" );

	// Note: A model in centimeters is 100 times too large for the engine, which uses meters
	ImGui::SeparatorText( "Units" );
	if( ImGui::Button( "cm to m", ImVec2( buttonWidth, 0.0f ) ) )
	{
		bake( "Centimeters to Meters", ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 0.01f, 0.01f, 0.01f ) ) );
		FrameModel();
	}
	ShowTooltip( "Shrinks the model 100 times, for models made in centimeters" );
	ImGui::SameLine();
	if( ImGui::Button( "m to cm", ImVec2( buttonWidth, 0.0f ) ) )
	{
		bake( "Meters to Centimeters", ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 100.0f, 100.0f, 100.0f ) ) );
		FrameModel();
	}
	ShowTooltip( "Grows the model 100 times, undoing cm to m" );

	ImGui::SeparatorText( "Front" );
	if( ToolButton( "Turn around", "Turns the model half a turn with its bones, clips and collider, for one that looks to +Z. Models look to -Z in the engine, and the Front view shows their face" ) )
	{
		ApplyEdit( "Turn Around", []( EditableModelSource& source ) {
			source.TurnAround();
			return true;
		} );
	}

	ImGui::SeparatorText( "Geometry" );

	// Note: The edits that change the surface also smooth the polygons around with this angle
	Inspector::EditSlider( "Smooth angle", m_AutoSmoothAngle, 0.0f, 180.0f, "%.0f deg" );
	ShowTooltip( "Faces meeting at up to this angle look smooth, sharper edges stay hard. 0 gives flat faces, 180 smooths everything. Shared with the Inspector and the edits that smooth again" );
	if( ToolButton( "Auto Smooth", "Works out every normal of the model from its faces with the smooth angle, replacing the file's normals, like Blender's Auto Smooth" ) )
	{
		const float angle = m_AutoSmoothAngle;
		ApplyToEveryGeometry( "Auto Smooth", [angle]( PolygonMesh& mesh ) {
			ModelOperations::AutoSmooth( mesh, angle );
			return true;
		} );
	}

	if( ToolButton( "Flip faces", "Turns every face around, for models that show their inside" ) )
	{
		ApplyToEveryGeometry( "Flip Faces", []( PolygonMesh& mesh ) {
			ModelOperations::FlipFaces( mesh );
			return true;
		} );
	}

	ImGui::Separator();
	DrawFlatAngle();
	if( ToolButton( "Merge flat faces", "Joins every group of neighboring faces that lie flat against each other into one polygon, like Blender's Limited Dissolve, so a triangulated cube becomes six quads. Flat areas that can't be one convex polygon join into several, and never across UV seams, mirrored textures or materials. Joined faces are smoothed again with the Auto Smooth angle. Drawing still cuts them into triangles" ) )
	{
		const float angle          = m_FlatAngle;
		const float smoothingAngle = m_AutoSmoothAngle;
		ApplyToEveryGeometry( "Merge Flat Faces", [angle, smoothingAngle]( PolygonMesh& mesh ) { return ModelOperations::MergeFlatFaces( mesh, angle, smoothingAngle ) > 0; } );
	}

	if( ToolButton( "Triangulate faces", "Cuts every face with more than three vertices into triangles, like Blender's Triangulate Faces, the same way drawing already does, so nothing on screen moves" ) )
	{
		ApplyToEveryGeometry( "Triangulate Faces", []( PolygonMesh& mesh ) { return ModelOperations::Triangulate( mesh ) > 0; } );
	}

	ImGui::Separator();
	Inspector::EditSlider( "Merge distance", m_MergeDistance, 0.0f, 0.01f, "%.5f" );
	ShowTooltip( "How close vertices must be to merge, in model units" );

	if( ToolButton( "Merge by distance", "Merges vertices closer than the distance above into one, like Blender's Merge by Distance, so faces that met at a seam move together" ) )
	{
		const float distance = m_MergeDistance;
		const float angle    = m_AutoSmoothAngle;
		ApplyToEveryGeometry( "Merge by Distance", [distance, angle]( PolygonMesh& mesh ) { return ModelOperations::MergeByDistance( mesh, distance, angle ) > 0; } );
	}

	if( ToolButton( "Remove unused", "Drops the vertices, UVs and normals no face uses" ) )
	{
		ApplyToEveryGeometry( "Remove Unused", []( PolygonMesh& mesh ) { return ModelOperations::RemoveUnused( mesh ) > 0; } );
	}

	ImGui::SeparatorText( "Bones" );
	ImGui::BeginDisabled( m_AnimationPanel.IsClipShown() );
	if( ToolButton( "Add bone", "Adds a root bone at the model's origin and selects it, to move it and add bones under it. Pick Rest to add bones" ) )
	{
		AddBoneUnder( ModelSource::kNoIndex );
	}
	ImGui::EndDisabled();

	m_AnimationPanel.DrawSummary();
}

void ModelEditor::UpdateAnimation()
{
	// Note: Edit mode shows the mesh at rest, where its vertices are, so the test pose only works in Object mode
	m_AnimationPanel.Update( m_EditorMode == EditorMode::Object );
	if( m_EditorMode == EditorMode::Object && !m_AnimationPanel.IsClipShown() )
	{
		m_AnimationPanel.BendBones( m_ColliderPanel.GetBentBones() );
	}

	Entity*                modelEntity = FindPreviewEntity( m_ModelId );
	PreviewModelComponent* preview     = modelEntity != nullptr ? modelEntity->GetComponent<PreviewModelComponent>() : nullptr;
	if( preview == nullptr )
		return;

	// Note: The preview reads the pose of this skeleton when it is drawn
	preview->SetSkeleton( &m_AnimationPanel.GetSkeleton() );

	// Note: The draw data has a mesh for each one of the source, in the same order
	const ModelSource&   source = m_Model.GetSource();
	const ModelDrawData& data   = m_Model.GetDrawData();
	std::vector<bool>    bHidden;
	for( u64 meshIndex = 0; meshIndex < data.meshes.size() && meshIndex < source.meshes.size(); ++meshIndex )
	{
		bHidden.insert( bHidden.end(), data.meshes[meshIndex].subMeshes.size(), m_Model.GetSource().meshStates[meshIndex].bHidden );
	}
	preview->SetHiddenSubMeshes( std::move( bHidden ) );
}

bool ModelEditor::IsTestPosing() const
{
	return m_EditorMode == EditorMode::Object && m_AnimationPanel.IsTestPosing();
}

void ModelEditor::SetTestPose( bool bOn )
{
	m_AnimationPanel.SetTestPose( bOn );
	m_bPoseDragging = false;
	m_bDrawSkeleton = m_bDrawSkeleton || bOn;
}

void ModelEditor::DrawStatistics()
{
	if( ImGui::Begin( kStatisticsWindow ) )
	{
		DrawCounts();
	}
	ImGui::End();
}

void ModelEditor::DrawCounts() const
{
	const ModelDrawData& data = m_Model.GetDrawData();

	u64                   subMeshCount = 0;
	std::set<std::string> materialSlots;
	for( const MeshData& mesh : data.meshes )
	{
		subMeshCount += mesh.subMeshes.size();
		for( const SubMeshData& subMesh : mesh.subMeshes )
		{
			materialSlots.insert( subMesh.materialSlot );
		}
	}

	// Note: Counts the vertices like Blender. The GPU has more, as a vertex with several normals or UVs is repeated
	const ModelSource& source        = m_Model.GetSource();
	u64                positionCount = 0;
	u64                polygonCount  = 0;
	for( const ModelSource::Mesh& mesh : source.meshes )
	{
		positionCount += mesh.geometry.positions.size();
		polygonCount += mesh.geometry.polygons.size();
	}
	const Vec3 size = data.GetBoundingVolume().GetSize();
	ImGui::Text( "%llu vertices   %llu edges   %llu faces   %llu triangles   %llu meshes   %llu sub-meshes   %llu materials   size %.3f x %.3f x %.3f",
	             static_cast<unsigned long long>( positionCount ),
	             static_cast<unsigned long long>( m_Model.GetEdgeCount() ),
	             static_cast<unsigned long long>( polygonCount ),
	             static_cast<unsigned long long>( data.GetTriangleCount() ),
	             static_cast<unsigned long long>( data.meshes.size() ),
	             static_cast<unsigned long long>( subMeshCount ),
	             static_cast<unsigned long long>( materialSlots.size() ),
	             size.x,
	             size.y,
	             size.z );
}

void ModelEditor::ShowMissingFiles( const std::string& path )
{
	if( m_MissingFilesOf != path )
	{
		m_MissingFilesOf = path;
		m_MissingFiles   = AssetFolders::FindMissingFiles( App::GetSession().GetResourceManager(), m_Model.GetSource(), IsObj( path ), m_FileFolder );
	}
	if( m_MissingFiles.empty() )
		return;

	constexpr u64 kMaxShown = 6;
	ImGui::TextColored( kColorOrange, "A game with only %s and the engine's assets won't find:", AssetFolders::GetName( m_FileFolder ).c_str() );
	for( u64 i = 0; i < m_MissingFiles.size() && i < kMaxShown; ++i )
	{
		ImGui::BulletText( "%s, in %s", m_MissingFiles[i].name.c_str(), AssetFolders::GetName( m_MissingFiles[i].folder ).c_str() );
	}
	if( m_MissingFiles.size() > kMaxShown )
	{
		ImGui::BulletText( "and %llu more, the log has them all after exporting", static_cast<unsigned long long>( m_MissingFiles.size() - kMaxShown ) );
	}
}

void ModelEditor::DrawNamePopup()
{
	if( m_NameRequest != NameAction::None )
	{
		// Note: Starts with the name of the model. Export uses the name of the file that was imported or last exported
		m_NameAction            = m_NameRequest;
		m_NameRequest           = NameAction::None;
		const std::string start = m_NameAction == NameAction::Export && !m_Model.GetExportPath().empty() ? std::filesystem::path( m_Model.GetExportPath() ).filename().string() : m_Model.GetName();
		std::strncpy( m_FileName, start.c_str(), sizeof( m_FileName ) - 1 );
		m_FileName[sizeof( m_FileName ) - 1] = '\0';

		const std::string exported = App::GetSession().GetResourceManager().Editor_FindFolder( m_Model.GetExportPath() );
		m_FileFolder               = m_NameAction == NameAction::Export && !exported.empty() ? exported : m_Model.GetFolder();
		m_MissingFilesOf.clear();
		ImGui::OpenPopup( "###File Name" );
	}

	const bool        bSaving = m_NameAction == NameAction::SaveAs;
	const std::string title   = std::string( bSaving ? "Save Model As" : "Export Model" ) + "###File Name";
	if( !ImGui::BeginPopupModal( title.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
		return;

	ImGui::TextDisabled( bSaving ? "A .gmodel" : "An .obj or .fbx, .fbx without an extension" );
	AssetFolders::DrawPicker( m_FileFolder );

	const std::string path = GetModelPath( m_Model, m_FileFolder, m_FileName, bSaving );
	ImGui::TextDisabled( "Goes to %s", m_FileName[0] != '\0' ? std::filesystem::path( path ).lexically_relative( m_FileFolder ).generic_string().c_str() : "..." );

	// Note: Asks before replacing a file, as undo can't bring it back
	std::error_code ec;
	if( m_FileName[0] != '\0' && std::filesystem::exists( path, ec ) )
	{
		ImGui::TextColored( kColorAccentBright, "%s is already there, %s replaces it", std::filesystem::path( path ).filename().string().c_str(), bSaving ? "saving" : "exporting" );
	}

	if( !bSaving )
	{
		if( !IsObj( path ) && !m_Model.GetSource().animationLib.IsEmpty() )
		{
			ImGui::Checkbox( "Clips", &m_bExportClips );
			ShowTooltip( "Also writes the clips in the .fbx, to open them in another program. They are written to their .clips either way" );
		}
		ShowMissingFiles( path );
	}

	if( DrawNamePrompt( bSaving ? "Save" : "Export", m_FileName, sizeof( m_FileName ) ) )
	{
		if( bSaving )
		{
			SaveModelAs( m_FileName, m_FileFolder );
		}
		else
		{
			ExportModel( m_FileName, m_FileFolder );
		}
	}
	ImGui::EndPopup();
}
