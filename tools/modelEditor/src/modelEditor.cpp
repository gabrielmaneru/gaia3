#include "modelEditor.h"

#include "components/previewModelComponent.h"
#include "gmodelFile.h"
#include "modelOperations.h"

#include <components/cameraComponent.h>
#include <components/lightComponent.h>
#include <components/modelComponent.h>
#include <core/app.h>
#include <core/log.h>
#include <core/time.h>
#include <editor/debugDraw.h>
#include <editor/editorIcons.h>
#include <editor/editorStyle.h>
#include <editor/inspector.h>
#include <gfx/color.h>
#include <gfx/material.h>
#include <gfx/model.h>
#include <gfx/model/polygonPrimitives.h>
#include <gfx/model/utils/objFile.h>
#include <gfx/shader.h>
#include <gfx/texture.h>
#include <math/conversions.h>
#include <math/geometry/polygon.h>
#include <math/geometry/raycast.h>
#include <math/mathDefines.h>
#include <math/mathHelpers.h>
#include <math/matrix.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>
#include <platform/input.h>
#include <system/resourceManager.h>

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

namespace
{
constexpr const char* kModelWindow      = "Model";
constexpr const char* kInspectorWindow  = "Inspector";
constexpr const char* kStatisticsWindow = "Statistics";
constexpr const char* kAssetWindow      = "Asset";
constexpr const char* kTimelineWindow   = "Timeline";

constexpr const char* kGroundModel = "plane";

// Note: From high up and to one side, so shapes read well
const Vec3 kSunDirection = Normalize( Vec3( -0.4f, -0.8f, -0.6f ) );

// Note: Of one sub-mesh when subMeshIndex is not -1
BoundingBox GetSelectionBoundingVolume( const ModelData& data, int meshIndex, int subMeshIndex )
{
	if( meshIndex < 0 )
		return BoundingBox();

	return subMeshIndex < 0 ? data.GetMeshBoundingVolume( meshIndex ) : data.GetSubMeshBoundingVolume( meshIndex, subMeshIndex );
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

const char* GetSlotLabel( const std::string& slot )
{
	return slot.empty() ? "(no material)" : slot.c_str();
}

std::vector<std::string> GetMaterialChoices( const ModelData& data )
{
	std::vector<std::string> choices = { "" };
	for( const MaterialData& material : data.materials )
	{
		if( std::find( choices.begin(), choices.end(), material.name ) == choices.end() )
		{
			choices.push_back( material.name );
		}
	}

	ResourceManager& manager = App::GetSession().GetResourceManager();
	for( const std::string& libraryFile : data.materialLibraries )
	{
		const shared<Material> library = manager.FindResource<Material>( std::filesystem::path( libraryFile ).stem().string(), true );
		if( library == nullptr )
			continue;

		for( const MaterialEntry& entry : library->GetEntries() )
		{
			if( std::find( choices.begin(), choices.end(), entry.data.name ) == choices.end() )
			{
				choices.push_back( entry.data.name );
			}
		}
	}
	return choices;
}

// Note: A save's extension replaces the name's, an export's only fills in a missing one
std::string GetModelPath( const std::string& folder, std::string_view name, bool bGModel )
{
	std::filesystem::path path = std::filesystem::path( folder ) / "models" / std::string( name );
	if( bGModel || !path.has_extension() )
	{
		path.replace_extension( bGModel ? ".gmodel" : ".fbx" );
	}
	return path.string();
}

bool IsObj( const std::string& path )
{
	const std::string extension = std::filesystem::path( path ).extension().string();
	return extension == ".obj" || extension == ".OBJ";
}

// Note: The models folder is made on the first save, a project may keep its models elsewhere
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

// Note: The path of the one clicked, each folder's under its name
template <typename TResource>
std::string DrawFileItems()
{
	std::string                     picked;
	const ResourceManager&          manager = App::GetSession().GetResourceManager();
	const std::vector<std::string>& folders = manager.GetFolders();
	for( auto folder = folders.rbegin(); folder != folders.rend(); ++folder )
	{
		const std::vector<ResourceFile> files = manager.GetFiles<TResource>( *folder );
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

void ShowTooltip( const char* text )
{
	ImGui::SetItemTooltip( "%s", text );
}

void ShowWrappedNote( const char* text )
{
	ImGui::PushTextWrapPos( 0.0f );
	ImGui::TextDisabled( "%s", text );
	ImGui::PopTextWrapPos();
}

bool ToolButton( const char* label, const char* tooltip )
{
	const bool bPressed = ImGui::Button( label, ImVec2( -1.0f, 0.0f ) );
	ShowTooltip( tooltip );
	return bPressed;
}

// Note: In AnimationClip::Target's order
const char* const kCurveTargetLabels[3] = { "Position", "Rotation", "Scale" };

ImU32 GetAxisColor( int axis, bool bSelected )
{
	const ImVec4 color = axis == 0 ? kColorAxisX : ( axis == 1 ? kColorAxisY : kColorAxisZ );
	return ImGui::ColorConvertFloat4ToU32( WithAlpha( color, bSelected ? 1.0f : 150.0f / 255.0f ) );
}

AnimationClip::Curve* FindCurve( AnimationClip& clip, const CurveRef& ref )
{
	if( ref.layer < 0 || ref.layer >= static_cast<int>( clip.layers.size() ) )
		return nullptr;

	std::vector<AnimationClip::Channel>& channels = clip.layers[ref.layer].channels;
	if( ref.channel < 0 || ref.channel >= static_cast<int>( channels.size() ) || ref.axis < 0 || ref.axis > 2 || !channels[ref.channel].curves[ref.axis].has_value() )
		return nullptr;

	return &*channels[ref.channel].curves[ref.axis];
}

const AnimationClip::Curve* FindCurve( const AnimationClip& clip, const CurveRef& ref )
{
	return FindCurve( const_cast<AnimationClip&>( clip ), ref );
}

// Note: Edges by their first position, then their second
bool IsBefore( u32 a, u32 b )
{
	return a < b;
}

bool IsBefore( int a, int b )
{
	return a < b;
}

bool IsBefore( const PolygonEdge& a, const PolygonEdge& b )
{
	return a.a != b.a ? a.a < b.a : a.b < b.b;
}

// Note: A sorted selection becomes just the value, or has it taken off or added when bToggle
template <typename T>
void ToggleSelected( std::vector<T>& selection, const T& value, bool bToggle )
{
	if( !bToggle )
	{
		selection = { value };
		return;
	}

	const auto valueIt = std::lower_bound( selection.begin(), selection.end(), value, []( const T& a, const T& b ) { return IsBefore( a, b ); } );
	if( valueIt != selection.end() && *valueIt == value )
	{
		selection.erase( valueIt );
	}
	else
	{
		selection.insert( valueIt, value );
	}
}

// Note: how 0 replaces the sorted selection with what was found, 1 adds it and -1 takes it off
template <typename T>
void CombineSelected( std::vector<T>& selection, std::vector<T> found, int how )
{
	auto before = []( const T& a, const T& b ) { return IsBefore( a, b ); };
	std::sort( found.begin(), found.end(), before );
	found.erase( std::unique( found.begin(), found.end() ), found.end() );

	std::vector<T> combined;
	if( how == 0 )
	{
		combined = std::move( found );
	}
	else if( how > 0 )
	{
		std::set_union( selection.begin(), selection.end(), found.begin(), found.end(), std::back_inserter( combined ), before );
	}
	else
	{
		std::set_difference( selection.begin(), selection.end(), found.begin(), found.end(), std::back_inserter( combined ), before );
	}
	selection = std::move( combined );
}

// Note: Weights are part of the geometry, a primitive given them is a plain mesh from then on
bool SetWeightOf( EditableModelAsset& asset, u32 meshIndex, const std::vector<u32>& positions, u32 bone, float weight )
{
	if( !ModelOperations::SetBoneWeight( asset, meshIndex, positions, bone, weight ) )
		return false;

	asset.MakeEditable( meshIndex );
	return true;
}

// Note: An eye, open while shown, dimmed and struck through while hidden. True when clicked
bool DrawEyeButton( bool bShown )
{
	const float  size    = ImGui::GetFrameHeight();
	const bool   bPushed = ImGui::InvisibleButton( "eye", ImVec2( size, size ) );
	const ImVec2 from    = ImGui::GetItemRectMin();
	const ImVec4 color   = ImGui::GetStyleColorVec4( bShown || ImGui::IsItemHovered() ? ImGuiCol_Text : ImGuiCol_TextDisabled );
	EditorIcons::Draw( ImGui::GetWindowDrawList(), bShown ? EditorIcon::Shown : EditorIcon::Hidden, Vec2( from.x + size * 0.5f, from.y + size * 0.5f ), size * 0.85f, color );
	return bPushed;
}
// Note: A small wire cube, its size a share of the distance from eye so it looks the same near or far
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
	// Note: The preview still points at the model, it draws nothing once released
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
	const std::string path = GetModelPath( folder, name, true );
	if( !MakeParentFolder( path ) || !m_Model.SaveAs( path ) )
		return false;

	App::GetSession().GetResourceManager().AddFile( path );
	return true;
}

bool ModelEditor::ExportModel( std::string_view name, const std::string& folder )
{
	const std::string path = GetModelPath( folder, name, false );
	if( !MakeParentFolder( path ) || !m_Model.Export( path ) )
		return false;

	ResourceManager& resources = App::GetSession().GetResourceManager();
	resources.AddFile( path );
	std::string missing;
	for( const AssetFolders::MissingFile& file : AssetFolders::FindMissingFiles( resources, m_Model.GetAsset(), IsObj( path ), folder ) )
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

	SelectBone( -1 );
	m_SelectedSubMesh = -1;
	ClearElementSelection();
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
	SelectBone( -1 );
	m_SelectedSubMesh = -1;
	ClearElementSelection();
	SetPendingTransform( ScaledTransform() );
	ShowModel();
}

void ModelEditor::FrameModel()
{
	Entity*    camera         = FindPreviewEntity( m_CameraId );
	const BoundingBox boundingVolume = GetShownBoundingVolume();
	if( camera == nullptr || boundingVolume.IsEmpty() )
		return;

	if( OrbitCameraComponent* orbit = camera->GetComponent<OrbitCameraComponent>() )
	{
		orbit->Frame( boundingVolume );
		m_OrbitDistance = orbit->GetDistance();
	}

	if( FreeCameraComponent* free = camera->GetComponent<FreeCameraComponent>() )
	{
		m_OrbitDistance = OrbitCameraComponent::GetFramingDistance( boundingVolume, free->GetHorizontalFOV() );
		camera->SetPosition( boundingVolume.GetCenter() - camera->GetRotation().Rotate( Vec3::V_Front ) * Scalar( m_OrbitDistance ) );
		FitFreeCamera( *free );
	}
}

void ModelEditor::FitFreeCamera( FreeCameraComponent& free ) const
{
	// Note: A model in centimeters is resized in the Asset tab rather than changing the speed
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
		// Note: The free camera reads its angles from the entity, which the orbit left looking the same way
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
		orbit->LookFrom( position, direction, m_OrbitDistance );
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

bool ModelEditor::ApplyEdit( std::string_view label, const std::function<bool( EditableModelAsset& )>& edit )
{
	if( !m_Model.Apply( label, edit ) )
		return false;

	ClampSelection();
	ShowModel();
	return true;
}

bool ModelEditor::ApplyGeometryEdit( std::string_view label, int bone, const std::function<bool( PolygonMesh& )>& edit )
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	if( meshIndex < 0 )
		return false;

	// Note: A primitive whose geometry changes is a plain mesh from then on
	return ApplyEdit( label, [meshIndex, &edit]( EditableModelAsset& asset ) {
		if( !edit( asset.meshes[meshIndex].geometry ) )
			return false;

		asset.MakeEditable( static_cast<u32>( meshIndex ) );
		return true;
	} );
}

bool ModelEditor::ApplyToEveryGeometry( std::string_view label, const std::function<bool( PolygonMesh& )>& edit )
{
	// Note: Only the meshes it changes stop being primitives
	return ApplyEdit( label, [&edit]( EditableModelAsset& asset ) {
		bool bChanged = false;
		for( u32 meshIndex = 0; meshIndex < asset.meshes.size(); ++meshIndex )
		{
			if( edit( asset.meshes[meshIndex].geometry ) )
			{
				asset.MakeEditable( meshIndex );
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
	// Note: A mesh's geometry is drawn at its bone's place
	const Matrix44 pending = GetMatrix44FromScaledTransform( GetPendingTransform() );
	return bone >= 0 ? pending * m_Model.GetAsset().GetBoneMatrix( static_cast<u32>( bone ) ) : pending;
}

bool ModelEditor::Undo()
{
	if( !m_Model.Undo() )
		return false;

	ClampSelection();
	ShowModel();
	return true;
}

bool ModelEditor::Redo()
{
	if( !m_Model.Redo() )
		return false;

	ClampSelection();
	ShowModel();
	return true;
}

bool ModelEditor::ApplyPendingTransform()
{
	const ScaledTransform pending = GetPendingTransform();
	if( pending.IsIdentity() )
		return false;

	const Matrix44 matrix = GetMatrix44FromScaledTransform( pending );
	SetPendingTransform( ScaledTransform() );
	return ApplyEdit( "Apply Transform", [&matrix]( EditableModelAsset& asset ) {
		asset.Transform( matrix );
		return true;
	} );
}

std::vector<u32> ModelEditor::GetSelectedPositions() const
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	if( geometry == nullptr || m_EditorMode == EditorMode::Object )
		return {};

	// Note: The active mesh's, the whole mesh or sub-mesh only while no other mesh has elements selected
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

	// Note: While a clip is shown it moves only to set keys. Several bones turn around their middle
	if( MovesSelectedBone() )
	{
		if( GetShownClip() != nullptr && !m_bAutoKey )
			return false;

		const Matrix44         pending = GetMatrix44FromScaledTransform( GetPendingTransform() );
		const std::vector<u32> bones   = GetMovedBones();
		Vec3                   center  = Vec3::V_Zero;
		for( const u32 bone : bones )
		{
			center += Vec3( ( pending * GetPosedObjectMatrix( bone ) ).col[3] );
		}
		const Matrix44 active = pending * GetPosedObjectMatrix( static_cast<u32>( m_SelectedBone ) );
		outTransform          = ScaledTransform( center * Scalar( 1.0f / static_cast<float>( bones.size() ) ), bones.size() == 1 ? GetScaledTransformFromMatrix44( active ).rotation : Quat(), Vec3::V_One );
		return true;
	}

	if( m_Model.IsEmpty() )
		return false;

	// Note: At the middle of the selected vertices of every mesh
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
	// Note: Local turns it with the active mesh, like Blender's Local orientation in Edit mode
	const bool bLocal = GetGizmo().GetSpace() == GizmoSpace::Local && m_SelectedBone >= 0;
	const Quat facing = bLocal ? GetScaledTransformFromMatrix44( GetBoneDrawMatrix( m_SelectedBone ) ).rotation : Quat();
	outTransform      = points.empty() ? GetPendingTransform() : ScaledTransform( GetCentroid( points ), facing, Vec3::V_One );
	return true;
}

std::vector<std::pair<int, std::vector<u32>>> ModelEditor::GetMovedPositions() const
{
	// Note: Every mesh with elements selected, or the active mesh or sub-mesh whole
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
	if( m_ColliderPanel.HasSelectedCorner() )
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
				m_SelectionDrag.startBoneMatrices.push_back( GetPosedObjectMatrix( bone ) );
			}
		}

		// Note: Every bone moves by the gizmo's move from where it started
		const ScaledTransform& start = m_SelectionDrag.start;
		if( m_bAffectPivotOnly && CanMovePivot() && m_SelectionDrag.bones.size() == 1 )
		{
			const Matrix44 pivot     = TransformInSpace( GetMatrix44FromScaledTransform( transform ) * Inverse( GetMatrix44FromScaledTransform( start ) ), GetMatrix44FromScaledTransform( GetPendingTransform() ) ) * m_SelectionDrag.startBoneMatrices[0];
			const u32      meshIndex = static_cast<u32>( m_Model.GetBoneMesh( m_SelectedBone ) );
			if( !m_Model.IsLiveEditing() )
			{
				m_Model.BeginLiveEdit( "Move Pivot" );
			}
			m_Model.UpdateLiveEdit( [meshIndex, &pivot]( EditableModelAsset& asset ) {
				if( ModelOperations::SetMeshPivot( asset, meshIndex, pivot ) )
				{
					asset.MakeEditable( meshIndex );
				}
			} );
			m_SelectionDrag.current = transform;
			return;
		}

		const char*           verb    = !( transform.rotation == start.rotation ) ? "Rotate" : !( transform.scale == start.scale ) ? "Scale"
		                                                                                                                                       : "Move";
		const Matrix44        move    = TransformInSpace( GetMatrix44FromScaledTransform( transform ) * Inverse( GetMatrix44FromScaledTransform( start ) ), GetMatrix44FromScaledTransform( GetPendingTransform() ) );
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

		// Note: Every frame moves the vertices from where they started. A bone squashed flat has no space of its own to
		// move its vertices in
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

		// Note: Named after what the first change did, like "Rotate Face"
		const ScaledTransform& start = m_SelectionDrag.start;
		const char*            verb  = !( transform.rotation == start.rotation ) ? "Rotate" : !( transform.scale == start.scale ) ? "Scale"
		                                                                                                                          : "Move";
		m_Model.BeginLiveEdit( std::string( verb ) + " " + ModelSelection::GetModeName( m_SelectionMode ) );
	}

	m_SelectionDrag.current = transform;

	// Note: Each mesh in its bone's own space
	const Matrix44 delta = GetMatrix44FromScaledTransform( transform ) * Inverse( GetMatrix44FromScaledTransform( m_SelectionDrag.start ) );
	const float    angle = m_AutoSmoothAngle;
	m_Model.UpdateLiveEdit( [this, &delta, angle]( EditableModelAsset& asset ) {
		for( const SelectionDrag::Mesh& dragged : m_SelectionDrag.meshes )
		{
			asset.MakeEditable( dragged.meshIndex );
			const Matrix44 move = TransformInSpace( delta, dragged.matrix );
			PolygonMesh&   mesh = asset.meshes[dragged.meshIndex].geometry;
			for( u64 i = 0; i < dragged.positions.size(); ++i )
			{
				mesh.positions[dragged.positions[i]] = TransformPoint( move, dragged.startPositions[i] );
			}

			// Note: Smoothed again as they move, like Blender's Auto Smooth
			ModelOperations::AutoSmooth( mesh, angle, dragged.polygons );
		}
	} );
}

void ModelEditor::MoveBones( const std::vector<u32>& bones, const std::vector<Matrix44>& modelMatrices, const char* verb )
{
	const bool bKey = GetShownClip() != nullptr;
	if( bones.empty() )
		return;

	// Note: Only the editor's test pose changes, not an edit, so it is neither saved nor undone
	if( IsTestPosing() )
	{
		m_bPoseDragging = true;
		for( u64 i = 0; i < bones.size(); ++i )
		{
			const u32      parent     = m_Model.GetAsset().skeleton.bones[bones[i]].parent;
			const Matrix44 parentPose = parent < m_Model.GetAsset().GetBoneCount() ? GetPosedObjectMatrix( parent ) : m_Model.GetAsset().skeleton.rootMatrix;
			if( bones[i] < m_TestPose.size() && parentPose.IsInvertible() )
			{
				m_TestPose[bones[i]] = GetScaledTransformFromMatrix44( Inverse( parentPose ) * modelMatrices[i] );
			}
		}
		PoseTestSkeleton();
		const Matrix44 world    = GetMatrix44FromScaledTransform( GetPendingTransform() ) * modelMatrices[0];
		m_SelectionDrag.current = ScaledTransform( Vec3( world.col[3] ), GetScaledTransformFromMatrix44( world ).rotation, Vec3::V_One );
		return;
	}

	if( !m_Model.IsLiveEditing() )
	{
		const u32   first  = bones[0];
		const bool  bJoint = m_Model.GetAsset().bones[first].bJoint;
		const char* what   = m_Model.GetBoneMesh( static_cast<int>( first ) ) >= 0 ? " Mesh" : ( bJoint ? " Bone" : " Group" );
		const char* plural = m_Model.GetBoneMesh( static_cast<int>( first ) ) >= 0 ? "es" : "s";
		m_Model.BeginLiveEdit( std::string( verb ) + what + ( bones.size() > 1 ? plural : "" ) + ( bKey ? ", Auto Key" : "" ) );
	}

	const Matrix44 world    = GetMatrix44FromScaledTransform( GetPendingTransform() ) * modelMatrices[0];
	m_SelectionDrag.current = ScaledTransform( Vec3( world.col[3] ), GetScaledTransformFromMatrix44( world ).rotation, Vec3::V_One );

	if( !bKey )
	{
		m_Model.UpdateLiveEdit( [&bones, &modelMatrices]( ModelAsset& asset ) {
			for( u64 i = 0; i < bones.size(); ++i )
			{
				ModelOperations::SetBoneModelMatrix( asset, bones[i], modelMatrices[i] );
			}
		} );
		return;
	}

	// Note: Inside each bone's posed parent, which doesn't move, as no moved bone is under another
	m_bAnimationPlays = false;
	m_AnimationTime   = static_cast<double>( GetCurrentFrame() ) / m_Model.GetAsset().animationLib.frameRate;
	const ModelAsset&      asset = m_Model.GetAsset();
	std::vector<u32>       keyed;
	std::vector<ScaledTransform> locals;
	for( u64 i = 0; i < bones.size(); ++i )
	{
		const u32      parent     = asset.skeleton.bones[bones[i]].parent;
		const Matrix44 parentPose = parent < asset.GetBoneCount() ? GetPosedObjectMatrix( parent ) : asset.skeleton.rootMatrix;
		if( parentPose.IsInvertible() )
		{
			keyed.push_back( bones[i] );
			locals.push_back( GetScaledTransformFromMatrix44( Inverse( parentPose ) * modelMatrices[i] ) );
		}
	}

	const u64 clipIndex = static_cast<u64>( m_AnimationClip );
	const i64 time      = GetCurrentKeyTime();
	m_Model.UpdateLiveEdit( [clipIndex, &keyed, time, &locals]( ModelAsset& edited ) {
		for( u64 i = 0; i < keyed.size(); ++i )
		{
			ModelOperations::KeyBoneTransform( edited, clipIndex, keyed[i], time, locals[i] );
		}
	} );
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
	camera->AddComponent<OrbitCameraComponent>()->SetHorizontalFOV( 70.0f );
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
	// Note: Without a model, a unit box, so the scene still shows a ground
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
			// Note: The grid takes its place in orthographic views, where the ground would hide or cut the model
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
	// Note: A scale of 0 squashes the model flat and can't be undone, so it is refused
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

void ModelEditor::ClampSelection()
{
	const int boneCount = static_cast<int>( m_Model.GetAsset().GetBoneCount() );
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

	// Note: Edits that keep the vertices and faces where they are keep the selection, in every mesh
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
	return ElementSelection{ std::exchange( m_SelectedVertices, {} ), std::exchange( m_SelectedEdges, {} ), std::exchange( m_SelectedFaces, {} ) };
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
	// Note: In Edit mode a mesh's row stands for all of it, as vertices, edges or faces by the selection mode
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
	std::map<int, ElementSelection> elements      = std::exchange( m_OtherElements, {} );
	elements[activeBone]                          = TakeActiveElements();

	std::vector<int> bones;
	if( bAllShown )
	{
		const EditableModelAsset& asset = m_Model.GetAsset();
		for( u64 meshIndex = 0; meshIndex < asset.meshes.size(); ++meshIndex )
		{
			const int bone = static_cast<int>( asset.meshes[meshIndex].bone );
			if( !asset.meshStates[meshIndex].bHidden && bone != activeBone )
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
	std::sort( positions.begin(), positions.end() );
	positions.erase( std::unique( positions.begin(), positions.end() ), positions.end() );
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

	// Note: The other meshes' elements stay
	SetActiveElements( {} );
	switch( m_SelectionMode )
	{
	case SelectionMode::Vertex:
		m_SelectedVertices = ModelSelection::GetMeshPositions( *geometry, -1 );
		std::sort( m_SelectedVertices.begin(), m_SelectedVertices.end() );
		break;
	case SelectionMode::Edge:
		CombineSelected( m_SelectedEdges, geometry->GetEdges(), 0 );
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
	// Note: Edit mode edits every shown mesh, the selected one is the active one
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

void ModelEditor::SelectBone( int bone )
{
	m_SelectedBone = bone;
	m_OtherSelectedBones.clear();
}

void ModelEditor::ToggleBone( int bone )
{
	// Note: A bone added becomes the active one, like in Blender
	if( bone == m_SelectedBone )
	{
		m_SelectedBone = m_OtherSelectedBones.empty() ? -1 : m_OtherSelectedBones.back();
		if( !m_OtherSelectedBones.empty() )
		{
			m_OtherSelectedBones.pop_back();
		}
		return;
	}

	const auto boneIt = std::find( m_OtherSelectedBones.begin(), m_OtherSelectedBones.end(), bone );
	if( boneIt != m_OtherSelectedBones.end() )
	{
		m_OtherSelectedBones.erase( boneIt );
		return;
	}

	if( m_SelectedBone >= 0 )
	{
		m_OtherSelectedBones.push_back( m_SelectedBone );
	}
	m_SelectedBone = bone;
}

bool ModelEditor::IsBoneSelected( int bone ) const
{
	return bone >= 0 && ( bone == m_SelectedBone || std::find( m_OtherSelectedBones.begin(), m_OtherSelectedBones.end(), bone ) != m_OtherSelectedBones.end() );
}

std::vector<u32> ModelEditor::GetMovedBones() const
{
	const ModelAsset& asset = m_Model.GetAsset();
	std::vector<int>  selected( m_OtherSelectedBones );
	selected.insert( selected.begin(), m_SelectedBone );

	std::vector<u32> moved;
	for( const int bone : selected )
	{
		// Note: The step limit stops a broken parent loop
		bool bUnderSelected = false;
		u64  steps          = 0;
		for( u32 parent = asset.skeleton.bones[bone].parent; parent < asset.GetBoneCount() && steps++ <= asset.GetBoneCount() && !bUnderSelected; parent = asset.skeleton.bones[parent].parent )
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
	// Note: A bone is only a place, it gets a length once it is away from its parent joint, a root is a reference frame
	const ModelAsset&        asset = m_Model.GetAsset();
	const u32                count = static_cast<u32>( asset.GetBoneCount() );
	auto                     joint = [&]( u32 bone ) { return Vec3( GetPosedObjectMatrix( bone ).col[3] ); };
	std::vector<BoneSegment> segments;
	for( u32 bone = 0; bone < count; ++bone )
	{
		if( !asset.bones[bone].bJoint )
			continue;

		const u32  parent = asset.skeleton.bones[bone].parent;
		const Vec3 place  = joint( bone );
		segments.push_back( { bone, parent < count && asset.bones[parent].bJoint ? joint( parent ) : place, place } );
	}
	return segments;
}

int ModelEditor::FindBoneAt( Vec2 pixel ) const
{
	if( !m_bDrawSkeleton )
		return -1;

	// Note: In pixels at a 100% display
	// Note: A joint wins over the bones meeting at it, then the bone along its parent's line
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
	// Note: Ctrl adds to the selection or takes off what is in it, like Windows
	const bool bToggle = ImGui::GetIO().KeyCtrl;
	m_BoneNameIndex    = -1;

	constexpr float kCornerReach = 8.0f;
	const Matrix44  pending      = GetMatrix44FromScaledTransform( GetPendingTransform() );
	if( m_ColliderPanel.Pick( GetModelProjection( pending ), pixel, kCornerReach * GetDisplayScale(), GetSurfacePoint( result, pixel ) ) )
		return;

	// Note: Drawn bones are picked first, they are drawn over the model
	const int pickedBone = m_EditorMode == EditorMode::Object ? FindBoneAt( pixel ) : -1;
	if( pickedBone >= 0 )
	{
		bToggle ? ToggleBone( pickedBone ) : SelectBone( pickedBone );
		m_SelectedSubMesh  = -1;
		m_bRevealSelection = true;
		return;
	}

	// Note: A click on the ground or the sky clears the selection, unless adding to it. Edit mode keeps its mesh
	const Entity*                modelEntity = FindPreviewEntity( m_ModelId );
	const PreviewModelComponent* preview     = modelEntity != nullptr ? modelEntity->GetComponent<PreviewModelComponent>() : nullptr;
	const ModelAsset::Lookups&   lookups     = m_Model.GetLookups();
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

	const int bone     = static_cast<int>( m_Model.GetAsset().meshes[lookups.triangleToMesh[result.triangle]].bone );
	m_bRevealSelection = true;
	if( m_EditorMode == EditorMode::Object )
	{
		bToggle ? ToggleBone( bone ) : SelectBone( bone );
		m_SelectedSubMesh = -1;
		return;
	}

	// Note: Every shown mesh is edited, the clicked one becomes the active one. Ctrl keeps the other meshes' elements
	if( !bToggle )
	{
		ClearElementSelection();
	}
	ActivateElementMesh( bone );

	// Note: The vertex and edge are found in the bone's own space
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
	// Note: Hidden meshes' triangles are folded to a point, so they hide nothing and the others keep their numbers
	const ModelData&           data    = m_Model.GetDrawData();
	const ModelAsset::Lookups& lookups = m_Model.GetLookups();
	const EditableModelAsset&  asset   = m_Model.GetAsset();
	std::vector<u32>           indices = data.indices;
	for( u64 triangle = 0; triangle < lookups.triangleToMesh.size() && triangle * 3 + 2 < indices.size(); ++triangle )
	{
		if( asset.meshStates[lookups.triangleToMesh[triangle]].bHidden )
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
	return meshIndex >= 0 && m_Model.GetAsset().meshStates[meshIndex].bHidden;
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

	// Note: What can't be seen can't stay selected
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
	// Note: Any face of the edited mesh with a pixel showing in the rectangle
	const ModelAsset::Lookups& lookups   = m_Model.GetLookups();
	const int                  meshIndex = m_Model.GetBoneMesh( m_SelectedBone );
	std::vector<u32>           polygons;
	for( const u32 triangle : depthMap.GetSeenTriangles() )
	{
		if( triangle < lookups.triangleToPolygon.size() && static_cast<int>( lookups.triangleToMesh[triangle] ) == meshIndex )
		{
			polygons.push_back( lookups.triangleToPolygon[triangle] );
		}
	}
	std::sort( polygons.begin(), polygons.end() );
	polygons.erase( std::unique( polygons.begin(), polygons.end() ), polygons.end() );
	return polygons;
}

void ModelEditor::OnViewportBoxSelected( Vec2 from, Vec2 to )
{
	// Note: Ctrl adds, like Windows. A thousandth of the model's size counts as on the surface
	const ImGuiIO&   io        = ImGui::GetIO();
	BoundingBox2D area;
	area.Add( from );
	area.Add( to );
	const float      tolerance = Max( GetShownBoundingVolume().GetRadius(), eps_6 ) * 1e-3f;
	const DepthMap   depthMap  = m_bSelectThrough ? DepthMap() : BuildViewDepthMap( area );
	const DepthMap*  seen      = m_bSelectThrough ? nullptr : &depthMap;
	const int        how       = io.KeyCtrl ? 1 : 0;

	const EditableModelAsset& asset = m_Model.GetAsset();
	if( m_EditorMode == EditorMode::Edit )
	{
		// Note: Every shown mesh, each in its own bone's space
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

	// Note: A mesh with a face the rectangle touches, seen or with Through behind, like Edit mode's faces, and a drawn
	// bone with its joint in it
	const Matrix44             pending = GetMatrix44FromScaledTransform( GetPendingTransform() );
	const ModelAsset::Lookups& lookups = m_Model.GetLookups();
	std::vector<bool>          bTouched( asset.meshes.size(), false );
	for( const u32 triangle : m_bSelectThrough ? std::vector<u32>() : depthMap.GetSeenTriangles() )
	{
		if( triangle < lookups.triangleToMesh.size() )
		{
			bTouched[lookups.triangleToMesh[triangle]] = true;
		}
	}
	std::vector<int> found;
	for( u32 meshIndex = 0; meshIndex < asset.meshes.size(); ++meshIndex )
	{
		const bool bThrough = m_bSelectThrough && !ModelSelection::FindPolygonsInRect( asset.meshes[meshIndex].geometry, GetModelProjection( pending * asset.GetMeshMatrix( meshIndex ) ), area ).empty();
		if( !asset.meshStates[meshIndex].bHidden && ( bTouched[meshIndex] || bThrough ) )
		{
			found.push_back( static_cast<int>( asset.meshes[meshIndex].bone ) );
		}
	}
	if( m_bDrawSkeleton )
	{
		const ScreenProjection projection = GetModelProjection( pending );
		for( u32 bone = 0; bone < asset.GetBoneCount(); ++bone )
		{
			Vec2 pixel;
			if( asset.bones[bone].bJoint && projection.Project( Vec3( GetPosedObjectMatrix( bone ).col[3] ), pixel ) && area.Contains( pixel ) )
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

	// Note: The active bone stays when it is still selected
	const int active = m_SelectedBone >= 0 && std::binary_search( selected.begin(), selected.end(), m_SelectedBone ) ? m_SelectedBone : ( selected.empty() ? -1 : selected.front() );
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
	const ModelAsset& asset = m_Model.GetAsset();
	if( m_EditorMode == EditorMode::Edit )
	{
		// Note: Every shown mesh
		ForEachEditedMesh( true, [this] { SelectAllInMesh(); } );
		PickActiveElementMesh();
		return;
	}

	// Note: Every mesh, and every bone while they are drawn
	for( u32 bone = 0; bone < asset.GetBoneCount(); ++bone )
	{
		const bool bShown = ( m_Model.GetBoneMesh( static_cast<int>( bone ) ) >= 0 && !IsMeshHidden( static_cast<int>( bone ) ) ) || ( asset.bones[bone].bJoint && m_bDrawSkeleton );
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
		ShowTooltip( "Writes the model to its .gmodel, whole: what FBX keeps, its materials as they are, its material libraries, which meshes are hidden and the primitives' sizes. A model not saved yet asks for a name" );

		if( ImGui::MenuItem( "Save As...", nullptr, false, !m_Model.IsEmpty() ) )
		{
			m_NameRequest = NameAction::SaveAs;
		}
		ShowTooltip( "Saves the model as a .gmodel in the models of an assets folder, by name" );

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
		ShowTooltip( "Writes the model into the models of an assets folder as an .obj or .fbx by the name's extension, .fbx without one. An OBJ's materials stay in their .mtl files. An FBX is written whole, with its bones, skins, materials and clips, its pivots and pre-rotations baked into plain transforms" );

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

	// Note: The gizmo's choices are buttons over the Viewport
	DrawSettingsMenu();
	DrawHelpMenu();
}

bool ModelEditor::DrawViewportOverlay( Vec2 position, Vec2 size )
{
	// Note: On a see-through background so the model shows around them
	const float margin = 8.0f * GetDisplayScale();
	ImGui::SetCursorScreenPos( ImVec2( position.x + margin, position.y + margin ) );

	PushToolbarStyle( GetDisplayScale() );

	bool bOver = GetGizmo().DrawButtons( true );

	// Note: What a click selects, the parts of a mesh in Edit mode and whole meshes in Object mode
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
	// Note: Like Blender's X-ray toggle
	ImGui::SameLine( 0.0f, margin * 2.0f );
	ImGui::PushStyleColor( ImGuiCol_Button, m_bSelectThrough ? kColorAccent : WithAlpha( kColorStrip, 0.85f ) );
	if( ImGui::Button( "Through" ) )
	{
		m_bSelectThrough = !m_bSelectThrough;
	}
	ImGui::PopStyleColor();
	bOver |= ImGui::IsItemHovered();
	ShowTooltip( "A rectangle dragged in the Viewport also selects what is hidden behind the model, like Blender's X-ray. Alt+Z. Ctrl+drag adds to the selection, A selects all and Alt+A nothing" );

	// Note: Switching keeps the view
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

	// Note: Like Blender's view name, "Front Ortho" or "User Persp"
	ImGui::SameLine( 0.0f, margin );
	const std::string viewPreview = std::string( ViewPresets::GetName( m_View ) ) + ( IsOrthographic() ? " Ortho" : " Persp" );
	const bool        bViewOpen   = ImGui::BeginCombo( "##View", viewPreview.c_str(), ImGuiComboFlags_WidthFitPreview );
	bOver |= ImGui::IsItemHovered();
	ShowTooltip( "Looks at the model from the front, a side, the top or the bottom, orthographic until the view is turned away, like Blender's numpad views. F1, F2 and F3, with Ctrl for the opposite side, and F4 switches between orthographic and perspective" );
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
	DrawTimeline();
	DrawNamePopup();
	DrawContextMenu();
	DrawShortcuts();
	DrawRenamePopup();
	DrawMaterialEditor();
	DrawNewMaterialPopup();
	DrawDebugShapes();

	// Note: A drag becomes one undo step once the gizmo, or a Transform field, is let go
	if( m_bPoseDragging && !GetGizmo().IsInUse() && !ImGui::IsAnyItemActive() )
	{
		m_bPoseDragging = false;
	}
	if( m_Model.IsLiveEditing() && !GetGizmo().IsInUse() && !ImGui::IsAnyItemActive() )
	{
		m_Model.EndLiveEdit();
	}

	// Note: Shortcuts only while no text field is being typed in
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

	// Note: Blender's numpad views on F1 to F3, for keyboards without a numpad, Ctrl for the opposite side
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

	// Note: Not while a held button flies the camera, which uses the letters too. The rest is in the right-click menu
	const bool bCameraHeld = Input::IsMouseButtonDown( eInputMouseButtons::RIGHT ) || Input::IsMouseButtonDown( eInputMouseButtons::MIDDLE );
	if( bCameraHeld )
		return;

	// Note: Like Unity's Q, W, E and R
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

	// Note: Like Blender's A, Alt+A and Alt+Z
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

	// Note: Like Blender's, the keys 1 to 4 also go to Edit mode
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

void ModelEditor::BuildDockLayout( u32& viewportNode )
{
	ImGuiID modelNode     = 0;
	ImGuiID remainingNode = 0;
	ImGui::DockBuilderSplitNode( viewportNode, ImGuiDir_Left, 0.2f, &modelNode, &remainingNode );

	ImGuiID timelineNode = 0;
	ImGuiID topNode      = 0;
	ImGui::DockBuilderSplitNode( remainingNode, ImGuiDir_Down, 0.28f, &timelineNode, &topNode );
	ImGui::DockBuilderDockWindow( kTimelineWindow, timelineNode );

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
	const ModelData& data   = m_Model.GetDrawData();
	const Matrix44   matrix = GetMatrix44FromScaledTransform( GetPendingTransform() );

	DrawGrid();
	if( const Entity* camera = FindPreviewEntity( m_CameraId ) )
	{
		m_ColliderPanel.DrawShapes( matrix, camera->GetPosition() );
	}

	// Note: Outlines show through the model, normals hide behind its surfaces
	if( m_bShowBoundingVolume )
	{
		debugDraw::DrawBox( data.GetBoundingVolume(), matrix, ToColor( kColorTextDisabled ), false );
	}

	if( m_SelectedBone >= 0 && m_Model.GetAsset().bones[m_SelectedBone].bJoint )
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

	// Note: Before the selection, so the selection is drawn on top
	const bool bMeshDebug = m_bDebugDrawMesh && GetSelectedGeometry() != nullptr;
	if( bMeshDebug )
	{
		DrawMeshDebug( GetSelectedBoneMatrix() );
	}

	// Note: Edit mode draws what every shown mesh has to pick, and the selected elements. The box of the mesh they are in
	// would only hide them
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

	// Note: While the menu is open, what its Add sits on
	if( m_ContextMesh >= 0 )
	{
		DrawContextFace( matrix );
	}
}

void ModelEditor::DrawGrid()
{
	// Note: In perspective a floor around the origin once there is a model, in orthographic views across the view
	const OrbitCameraComponent* orbit         = GetOrbitCamera();
	const bool                  bOrthographic = orbit != nullptr && orbit->IsOrthographic();
	if( !m_bShowGrid || ( !bOrthographic && m_Model.IsEmpty() ) )
		return;

	// Note: The two axes the grid lies along, the floor's X and Z unless the view looks along one of them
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

	// Note: A power of ten giving 10 to 100 lines across the view, every tenth one brighter, the axes in their colors
	const BoundingBox shown    = GetShownBoundingVolume();
	const float extent         = bOrthographic ? orbit->GetViewHalfWidth() * 1.5f : Max( m_OrbitDistance, shown.IsEmpty() ? 1.0f : shown.GetRadius() * 4.0f );
	const float step           = GetGridStep( extent * 2.0f, 10.0f );
	const Vec3  target         = bOrthographic ? orbit->GetTarget() : Vec3::V_Zero;
	const Color minor          = Color::V_Gray.WithAlpha( 0.25f );
	const Color major          = Color::V_Gray.WithAlpha( 0.6f );
	const Color axisColors[3] = { ToColor( kColorAxisX ), ToColor( kColorAxisY ), ToColor( kColorAxisZ ) };
	for( int side = 0; side < 2; ++side )
	{
		// Note: Each line holds this axis at one value and runs along the other
		const int   fixed  = axes[side];
		const int   runs   = axes[1 - side];
		const float center = target[fixed];
		const float middle = target[runs];
		for( i64 n = static_cast<i64>( std::ceil( ( center - extent ) / step ) ); static_cast<float>( n ) * step <= center + extent; ++n )
		{
			// Note: A hair above a ground at the origin, so the lines don't flicker on it
			Vec3 from          = bOrthographic ? Vec3::V_Zero : Vec3( 0.0f, extent * 1e-4f, 0.0f );
			from[fixed] = static_cast<float>( n ) * step;
			Vec3 to            = from;
			from[runs]  = middle - extent;
			to[runs]    = middle + extent;

			const Color& lineColor = n == 0 ? axisColors[runs] : ( n % 10 == 0 ? major : minor );
			debugDraw::DrawLine( from, to, lineColor );
		}
	}
}

void ModelEditor::DrawBoneShape( const Vec3& from, const Vec3& to, bool bSelected )
{
	// Note: A plain line without the bone model
	if( !m_bBoneShapeLoaded )
	{
		m_bBoneShapeLoaded = true;

		constexpr const char* kBoneModel = "bone";
		const shared<Model>   model      = App::GetSession().GetResourceManager().FindResource<Model>( kBoneModel );
		ModelAsset            shape;
		if( model != nullptr && ObjFile::Import( model->GetPath(), shape ) && !shape.meshes.empty() )
		{
			m_BoneShape      = shape.meshes[0].geometry;
			m_BoneShapeEdges = m_BoneShape.GetEdges();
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

	// Note: The shape's Y runs from joint to joint, scaled by the bone's length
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
	// Note: Each joint is a small cross, sized as a share of the distance like the selected vertices, so a root shows too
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

	// Note: A paler blue, so the selection still stands out on top
	const Color light   = Color::V_LightBlue;
	const Color edge    = light.WithAlpha( 0.7f );
	const Color fill    = light.WithAlpha( 0.15f );
	auto        toWorld = [&]( u32 position ) { return TransformPoint( transform, mesh.positions[position] ); };

	// Note: A side two faces share is drawn once, or it would look brighter than open edges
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

	// Note: Pulled a little toward the camera, or the lines would fight the surface they lie on for the depth
	const PolygonMesh& mesh    = *geometry;
	const Vec3         eye     = camera->GetPosition();
	auto               toWorld = [&]( u32 position ) {
		const Vec3 point = TransformPoint( transform, mesh.positions[position] );
		return point + ( eye - point ) * Scalar( 0.003f );
	};

	// Note: A box per vertex and a line per edge, as the mode picks them. Through draws them all again faintly over the
	// model, so what a rectangle takes behind it shows too
	const bool                     bBoxes = m_SelectionMode != SelectionMode::SubMesh;
	const bool                     bLines = m_SelectionMode != SelectionMode::Vertex;
	const std::vector<PolygonEdge> edges  = bLines ? mesh.GetEdges() : std::vector<PolygonEdge>();

	// Note: The selection's are drawn in the highlight color instead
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

	// Note: Over the model, so the selection shows from any side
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

	// Note: Every vertex of a selected vertex, edge or face, unless Sub-mesh mode which has no boxes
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
	const ModelData& data = m_Model.GetDrawData();
	if( data.normals.size() != data.positions.size() )
		return;

	// Note: A flattening transform has no inverse, nothing is drawn then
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

	// Note: A share of the model's size, so it reads the same on a cup and on a building
	const float length = Max( GetShownBoundingVolume().GetRadius(), 0.001f ) * 2.0f * m_NormalLength;

	for( u64 i = 0; i < data.positions.size(); ++i )
	{
		if( !bVertexShown[i] )
			continue;

		// Note: A vertex of a squashed polygon can have no normal
		const Vec3 turnedNormal = normalMatrix * data.normals[i];
		if( turnedNormal.LengthSq() <= 0.0f )
			continue;

		const Vec3 worldPosition = TransformPoint( transform, data.positions[i] );
		const Vec3 worldNormal   = Normalize( turnedNormal );

		// Note: Like the Normals draw mode
		const Color color( worldNormal.x * 0.5f + 0.5f, worldNormal.y * 0.5f + 0.5f, worldNormal.z * 0.5f + 0.5f );
		debugDraw::DrawLine( worldPosition, worldPosition + worldNormal * Scalar( length ), color );
	}
}

bool ModelEditor::RenameBone( int bone, const std::string& name )
{
	if( !ApplyEdit( "Rename", [bone, name]( EditableModelAsset& asset ) { return asset.RenameBone( static_cast<u32>( bone ), name ); } ) )
		return false;

	// Note: The Inspector's name field reads the new name
	m_BoneNameIndex = -1;
	return true;
}

bool ModelEditor::DeleteBone( int bone )
{
	const char* label = m_Model.GetBoneMesh( bone ) >= 0 ? "Delete Mesh" : ( m_Model.GetAsset().bones[bone].bJoint ? "Delete Bone" : "Delete Group" );
	if( !ApplyEdit( label, [bone]( EditableModelAsset& asset ) { return asset.DeleteBone( static_cast<u32>( bone ) ); } ) )
		return false;

	SelectBone( -1 );
	m_SelectedSubMesh = -1;
	m_BoneNameIndex   = -1;
	ClearElementSelection();
	return true;
}

bool ModelEditor::SetSubMeshMaterial( int bone, int subMeshIndex, const std::string& materialSlot )
{
	// Note: Not through ApplyGeometryEdit, a primitive keeps its shape and stays one
	const int meshIndex = m_Model.GetBoneMesh( bone );
	if( meshIndex < 0 || !ApplyEdit( "Change Material", [meshIndex, subMeshIndex, materialSlot]( EditableModelAsset& asset ) { return ModelOperations::SetMaterialSlot( asset.meshes[meshIndex].geometry, subMeshIndex, materialSlot ); } ) )
		return false;

	// Note: The sub-mesh can join another one using that material, so its mesh stays selected
	SelectBone( bone );
	m_SelectedSubMesh = -1;
	ClearElementSelection();
	return true;
}

bool ModelEditor::SplitSubMesh( int bone, int subMeshIndex )
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	u32       added     = ModelAsset::kNoIndex;
	if( meshIndex < 0 || !ApplyEdit( "Split Sub-mesh", [meshIndex, subMeshIndex, &added]( EditableModelAsset& asset ) {
		    added = asset.SplitSubMesh( static_cast<u32>( meshIndex ), static_cast<u64>( subMeshIndex ) );
		    return added != ModelAsset::kNoIndex;
	    } ) )
		return false;

	SelectBone( static_cast<int>( added ) );
	m_SelectedSubMesh  = -1;
	m_BoneNameIndex    = -1;
	m_bRevealSelection = true;
	ClearElementSelection();
	return true;
}

void ModelEditor::RequestRename( int bone )
{
	const ModelAsset& asset = m_Model.GetAsset();
	if( bone < 0 || bone >= static_cast<int>( asset.GetBoneCount() ) )
		return;

	m_RenameBone = bone;
	std::strncpy( m_RenameName, asset.skeleton.bones[bone].name.c_str(), sizeof( m_RenameName ) - 1 );
	m_RenameName[sizeof( m_RenameName ) - 1] = '\0';
	m_bRenameRequested                       = true;
}

bool ModelEditor::DrawMaterialChoices( int bone, int subMeshIndex )
{
	const ModelData&   data    = m_Model.GetDrawData();
	const std::string& current = GetDrawMesh( bone )->subMeshes[subMeshIndex].materialSlot;
	for( const std::string& choice : GetMaterialChoices( data ) )
	{
		if( ImGui::MenuItem( GetSlotLabel( choice ), nullptr, choice == current ) && choice != current )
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

void ModelEditor::DrawBoneRow( int bone, bool& bEdited, bool bSkeleton )
{
	static const MeshData kNoMesh;
	const ModelAsset&     asset     = m_Model.GetAsset();
	const int             boneCount = static_cast<int>( asset.GetBoneCount() );
	const int             meshIndex = m_Model.GetBoneMesh( bone );
	const MeshData&       mesh      = meshIndex >= 0 ? *GetDrawMesh( bone ) : kNoMesh;

	// Note: Joints go in the skeleton section, the rest with the meshes
	std::vector<int> children;
	for( int child = 0; child < boneCount; ++child )
	{
		if( asset.skeleton.bones[child].parent == static_cast<u32>( bone ) && asset.bones[child].bJoint == bSkeleton )
		{
			children.push_back( child );
		}
	}

	if( bSkeleton && m_SkeletonOpenRequest != 0 )
	{
		ImGui::SetNextItemOpen( m_SkeletonOpenRequest > 0 );
	}

	ImGuiTreeNodeFlags nodeFlags = ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_SpanAvailWidth;
	if( mesh.subMeshes.empty() && children.empty() )
	{
		nodeFlags |= ImGuiTreeNodeFlags_Leaf;
	}
	// Note: In Edit mode a mesh's row is selected while some of it is
	const bool bRowSelected = m_EditorMode == EditorMode::Edit && meshIndex >= 0 ? HasElementsIn( bone ) : IsBoneSelected( bone ) && ( bone != m_SelectedBone || m_SelectedSubMesh < 0 );
	if( bRowSelected )
	{
		nodeFlags |= ImGuiTreeNodeFlags_Selected;
	}

	const std::string& name     = asset.skeleton.bones[bone].name;
	const bool         bSkinned = meshIndex >= 0 && !asset.meshes[meshIndex].skin.IsEmpty();
	const std::string  details  = meshIndex >= 0 ? std::to_string( GetMeshTriangleCount( mesh ) ) + " tris" + ( bSkinned ? ", skinned" : "" ) : ( asset.bones[bone].bJoint ? ( asset.bones[bone].bDeform ? "bone" : "bone, no deform" ) : "" );
	const std::string  shownName = name.empty() ? std::string( "(unnamed)" ) : name;
	const char*        tag       = meshIndex >= 0 ? PolygonPrimitives::GetName( m_Model.GetAsset().meshStates[meshIndex].primitive.shape ) : "";
	const std::string  rowLabel  = shownName + "  " + ( *tag != '\0' ? std::string( tag ) + "  " : std::string() ) + details;

	// Note: After a click in the Viewport, the picked mesh opens and scrolls into view
	const bool bRevealHere = m_bRevealSelection && bone == m_SelectedBone;
	if( bRevealHere && m_SelectedSubMesh >= 0 )
	{
		ImGui::SetNextItemOpen( true );
	}

	// Note: The selected bone's parents open too, so a bone deep in the skeleton shows
	if( m_bRevealSelection && m_SelectedBone >= 0 && bone != m_SelectedBone )
	{
		u64 steps = 0;
		for( u32 parent = asset.skeleton.bones[m_SelectedBone].parent; parent < asset.GetBoneCount() && steps++ <= asset.GetBoneCount(); parent = asset.skeleton.bones[parent].parent )
		{
			if( parent == static_cast<u32>( bone ) )
			{
				ImGui::SetNextItemOpen( true );
				break;
			}
		}
	}

	// Note: The eye at the row's end takes its own clicks
	const bool bHidden = IsMeshHidden( bone );
	if( bHidden )
	{
		ImGui::PushStyleColor( ImGuiCol_Text, ImGui::GetStyleColorVec4( ImGuiCol_TextDisabled ) );
	}
	const bool bOpen = ImGui::TreeNodeEx( reinterpret_cast<void*>( static_cast<intptr_t>( bone ) ), nodeFlags | ImGuiTreeNodeFlags_AllowOverlap, "%s", rowLabel.c_str() );
	if( bHidden )
	{
		ImGui::PopStyleColor();
	}

	// Note: A primitive's shape is framed like a tag after its name, while the Inspector can still change its sizes
	if( *tag != '\0' )
	{
		const float  left        = ImGui::GetItemRectMin().x + ImGui::GetTreeNodeToLabelSpacing() + ImGui::CalcTextSize( ( shownName + "  " ).c_str() ).x;
		const float  width       = ImGui::CalcTextSize( tag ).x;
		const ImVec2 topLeft     = ImVec2( left - 3.0f, ImGui::GetItemRectMin().y + 1.0f );
		const ImVec2 bottomRight = ImVec2( left + width + 3.0f, ImGui::GetItemRectMax().y - 1.0f );
		ImGui::GetWindowDrawList()->AddRect( topLeft, bottomRight, ImGui::GetColorU32( ImGuiCol_TextDisabled ), 3.0f );
	}
	if( bRevealHere )
	{
		ImGui::SetScrollHereY();
		m_bRevealSelection = false;
	}
	// Note: Like Explorer in both modes, Ctrl adds the row or takes it off and Shift selects the rows from the last one
	// clicked, as they were shown last frame. In Edit mode a mesh's row selects all of it
	m_ShownRowsBuilding.push_back( bone );
	const bool bEditRows = m_EditorMode == EditorMode::Edit && meshIndex >= 0;
	if( bEditRows && ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen() && !bHidden )
	{
		const ImGuiIO& io     = ImGui::GetIO();
		const auto     anchor = std::find( m_ShownRows.begin(), m_ShownRows.end(), m_RowAnchor );
		const auto     here   = std::find( m_ShownRows.begin(), m_ShownRows.end(), bone );
		if( io.KeyShift && anchor != m_ShownRows.end() && here != m_ShownRows.end() )
		{
			ClearElementSelection();
			for( auto row = Min( anchor, here ); row <= Max( anchor, here ); ++row )
			{
				if( *row != bone && m_Model.GetBoneMesh( *row ) >= 0 && !IsMeshHidden( *row ) )
				{
					SelectWholeMesh( *row, RowClick::Add );
				}
			}
			SelectWholeMesh( bone, RowClick::Add ); // Note: Last, so the clicked row is the active one
		}
		else
		{
			SelectWholeMesh( bone, io.KeyCtrl ? RowClick::Toggle : RowClick::Replace );
			m_RowAnchor = bone;
		}
	}
	else if( ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen() )
	{
		const ImGuiIO& io     = ImGui::GetIO();
		const bool     bMulti = m_EditorMode == EditorMode::Object;
		const auto     anchor = std::find( m_ShownRows.begin(), m_ShownRows.end(), m_RowAnchor );
		const auto     here   = std::find( m_ShownRows.begin(), m_ShownRows.end(), bone );
		if( bMulti && io.KeyShift && anchor != m_ShownRows.end() && here != m_ShownRows.end() )
		{
			SelectBone( -1 );
			for( auto row = Min( anchor, here ); row <= Max( anchor, here ); ++row )
			{
				if( *row != bone )
				{
					ToggleBone( *row );
				}
			}
			ToggleBone( bone ); // Note: Last, so the clicked row is the active one
		}
		else if( bMulti && io.KeyCtrl )
		{
			ToggleBone( bone );
			m_RowAnchor = bone;
		}
		else
		{
			SelectBone( bone );
			m_RowAnchor = bone;
		}
		m_SelectedSubMesh = -1;
		ClearElementSelection();
	}

	// Note: Like Blender's outliner
	if( ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked( ImGuiMouseButton_Left ) && !ImGui::IsItemToggledOpen() )
	{
		RequestRename( bone );
	}

	if( ImGui::BeginPopupContextItem() )
	{
		// Note: Like Explorer, a right click on a selected row keeps the selection
		if( ImGui::IsWindowAppearing() && !IsBoneSelected( bone ) )
		{
			SelectBone( bone );
			m_SelectedSubMesh = -1;
			ClearElementSelection();
		}
		bEdited = DrawBoneContextMenu( bone );
		ImGui::EndPopup();
	}

	if( meshIndex >= 0 && !bEdited )
	{
		ImGui::SameLine();
		const float size = ImGui::GetFrameHeight();
		ImGui::SetCursorPosX( ImGui::GetCursorPosX() + Max( ImGui::GetContentRegionAvail().x - size, 0.0f ) );
		ImGui::PushID( bone );
		if( DrawEyeButton( !bHidden ) )
		{
			SetMeshHidden( bone, !bHidden );
		}
		ImGui::SetItemTooltip( bHidden ? "Show the mesh" : "Hide the mesh, it can't be selected while hidden" );
		ImGui::PopID();
	}

	if( !bOpen )
		return;

	for( int subMeshIndex = 0; subMeshIndex < static_cast<int>( mesh.subMeshes.size() ) && !bEdited; ++subMeshIndex )
	{
		const SubMeshData& subMesh       = mesh.subMeshes[subMeshIndex];
		const std::string  subMeshLabel  = std::string( GetSlotLabel( subMesh.materialSlot ) ) + "  " + std::to_string( subMesh.indexCount / 3 ) + " tris";
		const bool         bSelected     = bone == m_SelectedBone && subMeshIndex == m_SelectedSubMesh;
		const int          subMeshItemId = bone * 1000 + subMeshIndex;

		ImGui::PushID( subMeshItemId );
		if( ImGui::Selectable( subMeshLabel.c_str(), bSelected ) )
		{
			SelectBone( bone );
			m_SelectedSubMesh = subMeshIndex;
			ClearElementSelection();
		}

		if( ImGui::BeginPopupContextItem() )
		{
			if( ImGui::IsWindowAppearing() )
			{
				SelectBone( bone );
				m_SelectedSubMesh = subMeshIndex;
				ClearElementSelection();
			}
			bEdited = DrawSubMeshContextMenu( bone, subMeshIndex );
			ImGui::EndPopup();
		}
		ImGui::PopID();
	}

	for( u64 i = 0; i < children.size() && !bEdited; ++i )
	{
		DrawBoneRow( children[i], bEdited, bSkeleton );
	}

	ImGui::TreePop();
}

void ModelEditor::DrawModelPanel()
{
	if( ImGui::Begin( kModelWindow ) )
	{
		if( m_Model.IsEmpty() )
		{
			ImGui::TextDisabled( "No model, use File > Load, Import or Add" );
		}
		else
		{
			ImGui::Text( "%s%s", m_Model.GetName().c_str(), m_Model.IsModified() ? " *" : "" );
			ImGui::TextDisabled( "%s, %s", AssetFolders::GetName( m_Model.GetFolder() ).c_str(), m_Model.GetSourcePath().empty() ? "not saved as a .gmodel yet" : "saved as a .gmodel" );
			ImGui::SetItemTooltip( "Its assets folder, %s", m_Model.GetFolder().c_str() );
			ImGui::Separator();

			// Note: A bone whose parent is in the other section starts its own tree
			m_ShownRowsBuilding.clear();
			const ModelAsset& asset       = m_Model.GetAsset();
			const bool        bBones      = std::any_of( asset.bones.begin(), asset.bones.end(), []( const ModelAsset::BoneDetails& details ) { return details.bJoint; } );
			bool              bEdited     = false;
			auto              drawSection = [&]( bool bSkeleton ) {
				for( int bone = 0; bone < static_cast<int>( asset.GetBoneCount() ) && !bEdited; ++bone )
				{
					const u32  parent  = asset.skeleton.bones[bone].parent;
					const bool bIsRoot = parent >= asset.GetBoneCount() || asset.bones[parent].bJoint != bSkeleton;
					if( asset.bones[bone].bJoint == bSkeleton && bIsRoot )
					{
						DrawBoneRow( bone, bEdited, bSkeleton );
					}
				}

				if( ImGui::IsWindowHovered() && ImGui::IsMouseClicked( ImGuiMouseButton_Left ) && !ImGui::IsAnyItemHovered() )
				{
					SelectBone( -1 );
					m_SelectedSubMesh = -1;
					ClearElementSelection();
				}
			};

			ImGui::SeparatorText( "Meshes" );
			// Note: Up to half the panel, with a skeleton below
			if( bBones )
			{
				ImGui::SetNextWindowSizeConstraints( ImVec2( 0.0f, ImGui::GetFrameHeightWithSpacing() ), ImVec2( FLT_MAX, ImGui::GetContentRegionAvail().y * 0.5f ) );
			}
			if( ImGui::BeginChild( "##Meshes", ImVec2( 0.0f, 0.0f ), bBones ? ImGuiChildFlags_AutoResizeY : ImGuiChildFlags_None ) )
			{
				drawSection( false );
			}
			ImGui::EndChild();

			if( bBones && !bEdited )
			{
				ImGui::SeparatorText( "Skeleton" );

				ImGui::PushStyleColor( ImGuiCol_Button, m_bDrawSkeleton ? kColorAccent : ImGui::GetStyleColorVec4( ImGuiCol_Button ) );
				if( ImGui::SmallButton( "Draw bones" ) )
				{
					m_bDrawSkeleton = !m_bDrawSkeleton;
				}
				ImGui::PopStyleColor();
				ShowTooltip( "Draws the skeleton over the model, a bone from each joint to its children, the selected one in blue" );
				ImGui::SameLine();
				if( ImGui::SmallButton( "Expand all" ) )
				{
					m_SkeletonOpenRequest = 1;
				}
				ShowTooltip( "Opens every bone of the list" );
				ImGui::SameLine();
				if( ImGui::SmallButton( "Collapse all" ) )
				{
					m_SkeletonOpenRequest = -1;
				}
				ShowTooltip( "Closes every bone of the list" );
				ImGui::SameLine();
				ImGui::PushStyleColor( ImGuiCol_Button, m_bShowWeights ? kColorAccent : ImGui::GetStyleColorVec4( ImGuiCol_Button ) );
				if( ImGui::SmallButton( "Weights" ) )
				{
					m_bShowWeights = !m_bShowWeights;
				}
				ImGui::PopStyleColor();
				ShowTooltip( "Colors the skinned meshes by how much the last selected bone moves them, blue for none to red for all, bending with the pose" );
				ImGui::SameLine();
				ImGui::BeginDisabled( GetShownClip() != nullptr );
				ImGui::PushStyleColor( ImGuiCol_Button, m_bTestPose ? kColorAccent : ImGui::GetStyleColorVec4( ImGuiCol_Button ) );
				if( ImGui::SmallButton( "Pose" ) )
				{
					SetTestPose( !m_bTestPose );
				}
				ImGui::PopStyleColor();
				ImGui::EndDisabled();
				ShowTooltip( "Like Blender's Pose Position, turning or moving a bone with the gizmo poses it and the skinned meshes bend with their weights, to test them. The rest pose doesn't change, and the pose isn't saved or undone. Off while a clip is shown" );
				if( m_bTestPose )
				{
					ImGui::SameLine();
					if( ImGui::SmallButton( "Reset Pose" ) )
					{
						ResetTestPose();
					}
					ShowTooltip( "Puts every bone back at rest" );
				}

				if( ImGui::BeginChild( "##Skeleton" ) )
				{
					drawSection( true );
				}
				ImGui::EndChild();
				m_SkeletonOpenRequest = 0;
			}
			m_ShownRows = m_ShownRowsBuilding;
		}
	}
	ImGui::End();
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

void ModelEditor::RequestMaterialEdit( const std::string& materialName )
{
	// Note: The model's own materials first, as drawing looks them up first
	if( const MaterialData* material = m_Model.GetAsset().FindMaterial( materialName ) )
	{
		m_EditedMaterial        = *material;
		m_bEditingModelMaterial = true;
		m_EditedLibrary.clear();
		m_bMaterialEditRequested = true;
		return;
	}

	ResourceManager& manager = App::GetSession().GetResourceManager();
	for( const std::string& libraryFile : m_Model.GetDrawData().materialLibraries )
	{
		const std::string      libraryName = std::filesystem::path( libraryFile ).stem().string();
		const shared<Material> library     = manager.FindResource<Material>( libraryName, true );
		const MaterialEntry*   entry       = library != nullptr && !materialName.empty() ? library->FindEntry( materialName ) : nullptr;
		if( entry == nullptr )
			continue;

		m_EditedMaterial         = entry->data;
		m_bEditingModelMaterial  = false;
		m_EditedLibrary          = libraryName;
		m_bMaterialEditRequested = true;
		return;
	}

	GAIA_WARN( "Model Editor: {} is the engine's material or isn't in the model's libraries, it can't be edited here, make a new one instead", materialName.empty() ? std::string( "(no material)" ) : materialName );
}

bool ModelEditor::DrawTexturePicker( const char* label, std::string& textureName, const char* tooltip )
{
	bool bChanged = false;
	Inspector::PropertyLabel( label );
	if( ImGui::BeginCombo( Inspector::HiddenLabel( label ).c_str(), textureName.empty() ? "(none)" : textureName.c_str(), ImGuiComboFlags_HeightLarge ) )
	{
		if( ImGui::Selectable( "(none)", textureName.empty() ) && !textureName.empty() )
		{
			textureName.clear();
			bChanged = true;
		}

		for( const std::string& name : App::GetSession().GetResourceManager().GetResourceNames<Texture>() )
		{
			if( ImGui::Selectable( name.c_str(), name == textureName ) && name != textureName )
			{
				textureName = name;
				bChanged    = true;
			}
		}
		ImGui::EndCombo();
	}
	ShowTooltip( tooltip );
	return bChanged;
}

void ModelEditor::DrawMaterialEditor()
{
	constexpr const char* kMaterialEditorPopup = "Edit Material";
	if( m_bMaterialEditRequested )
	{
		m_bMaterialEditRequested = false;
		ImGui::OpenPopup( kMaterialEditorPopup );
	}

	if( !ImGui::BeginPopupModal( kMaterialEditorPopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
		return;

	MaterialData& material = m_EditedMaterial;
	ImGui::Text( "Material %s", material.name.c_str() );
	ShowWrappedNote( m_bEditingModelMaterial ? "Stored in the model. Apply makes it an undo step, saved with the model" : "In a .mtl library. Apply writes it to its file, every model using it changes" );
	if( !m_bEditingModelMaterial )
	{
		ResourceManager&       manager = App::GetSession().GetResourceManager();
		const shared<Material> library = manager.FindResource<Material>( m_EditedLibrary );
		const std::string      path( library != nullptr ? library->GetPath() : "" );
		ImGui::Text( "%s.mtl in %s", m_EditedLibrary.c_str(), AssetFolders::GetName( manager.FindFolder( path ) ).c_str() );
		ImGui::SetItemTooltip( "%s", path.c_str() );
	}
	ImGui::Separator();

	const float fieldWidth = 320.0f * GetDisplayScale();
	ImGui::PushItemWidth( fieldWidth );

	ImGui::SeparatorText( "Color" );
	Inspector::PropertyLabel( "Color" );
	ImGui::ColorEdit3( "##Color", &material.diffuseColor.r );
	ShowTooltip( "The surface's color, multiplied by the color texture when there is one" );
	DrawTexturePicker( "Color texture", material.diffuseTexture, "The surface's color, its alpha the cut-out when there is no mask" );
	DrawTexturePicker( "Cut-out mask", material.opacityTexture, "Pixels the mask marks as see-through aren't drawn, like the gaps between leaves. Its alpha, or its red channel for a gray mask" );
	DrawTexturePicker( "Normal map", material.normalTexture, "Bends the surface's lighting with a tangent-space normal map" );

	ImGui::SeparatorText( "Emissive" );
	bool bEmissiveColor = material.emissiveColor.has_value();
	Inspector::PropertyLabel( "Emissive color" );
	if( ImGui::Checkbox( "##EmissiveColorOn", &bEmissiveColor ) )
	{
		material.emissiveColor = bEmissiveColor ? std::optional<Color>( material.GetEmissiveColor() ) : std::nullopt;
	}
	ShowTooltip( "Without it the emissive texture glows as painted, and nothing glows without a texture" );
	if( material.emissiveColor.has_value() )
	{
		ImGui::SameLine();
		ImGui::ColorEdit3( "##EmissiveColor", &material.emissiveColor->r, ImGuiColorEditFlags_HDR | ImGuiColorEditFlags_Float );
		ShowTooltip( "Light the surface gives off whatever lights the scene has, above 1 for a stronger glow. It multiplies the emissive texture" );
	}
	DrawTexturePicker( "Emissive texture", material.emissiveTexture, "Where the surface glows and in which color, black gives off nothing" );

	// Note: FBX's materials are Phong ones, with no place for these
	ImGui::SeparatorText( "Surface" );
	ImGui::BeginDisabled( m_bEditingModelMaterial );
	bool bRoughness = material.roughness >= 0.0f;
	Inspector::PropertyLabel( "Roughness" );
	if( ImGui::Checkbox( "##RoughnessOn", &bRoughness ) )
	{
		material.roughness = bRoughness ? material.GetRoughness() : -1.0f;
	}
	ShowTooltip( "PBR roughness from 0, a mirror, to 1, chalk. Without it the shininess sets it" );
	if( bRoughness )
	{
		ImGui::SameLine();
		ImGui::SliderFloat( "##Roughness", &material.roughness, 0.0f, 1.0f, "%.2f" );
	}
	DrawTexturePicker( "Roughness texture", material.roughnessTexture, "Roughness per pixel, from the texture's red channel, multiplied by the value above" );

	bool bMetallic = material.metallic >= 0.0f;
	Inspector::PropertyLabel( "Metallic" );
	if( ImGui::Checkbox( "##MetallicOn", &bMetallic ) )
	{
		material.metallic = bMetallic ? material.GetMetallic() : -1.0f;
	}
	ShowTooltip( "PBR metallic, 0 for everything but bare metal, 1 for metal" );
	if( bMetallic )
	{
		ImGui::SameLine();
		ImGui::SliderFloat( "##Metallic", &material.metallic, 0.0f, 1.0f, "%.2f" );
	}
	DrawTexturePicker( "Metallic texture", material.metallicTexture, "Metallic per pixel, from the texture's red channel, multiplied by the value above" );
	ImGui::EndDisabled();

	Inspector::PropertyLabel( "Shininess" );
	ImGui::DragFloat( "##Shininess", &material.shininess, 1.0f, 0.0f, 1000.0f, "%.1f" );
	ShowTooltip( "The classic shininess exponent, only used for roughness when there is no roughness value or texture" );

	ImGui::BeginDisabled( m_bEditingModelMaterial );
	Inspector::PropertyLabel( "Two-sided" );
	ImGui::Checkbox( "##TwoSided", &material.bTwoSided );
	ShowTooltip( "Draws both sides of each face, for single sheets like leaves" );
	Inspector::PropertyLabel( "Shader" );
	if( ImGui::BeginCombo( "##Shader", material.shader.c_str() ) )
	{
		for( const std::string& name : App::GetSession().GetResourceManager().GetResourceNames<Shader>() )
		{
			if( ImGui::Selectable( name.c_str(), name == material.shader ) )
			{
				material.shader = name;
			}
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "The shader the material draws with" );
	ImGui::EndDisabled();
	if( m_bEditingModelMaterial )
	{
		ShowWrappedNote( "An FBX material has no place for roughness, metallic, two-sided or the shader, they come from its shininess and the engine's defaults" );
	}

	ImGui::PopItemWidth();
	ImGui::Separator();
	if( ImGui::Button( "Apply" ) )
	{
		ApplyMaterialEdit();
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if( ImGui::Button( "Cancel" ) )
	{
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

bool ModelEditor::ApplyMaterialEdit()
{
	const MaterialData edited = m_EditedMaterial;
	if( m_bEditingModelMaterial )
	{
		return ApplyEdit( "Edit Material", [&edited]( ModelAsset& asset ) {
			for( MaterialData& material : asset.materials )
			{
				if( material.name == edited.name )
				{
					material = edited;
					return true;
				}
			}
			return false;
		} );
	}

	// Note: Updated where it is loaded, so every model drawing with it changes at once
	const shared<Material> library = App::GetSession().GetResourceManager().FindResource<Material>( m_EditedLibrary, true );
	if( library == nullptr || !library->UpdateEntry( edited ) )
	{
		GAIA_ERROR( "Model Editor: material {} of {} couldn't be changed", edited.name, m_EditedLibrary );
		return false;
	}
	if( !library->SaveEntries() )
		return false;

	GAIA_INFO( "Model Editor: saved material {} to {}", edited.name, library->GetPath() );
	return true;
}

void ModelEditor::RequestNewMaterial( int bone, int subMeshIndex )
{
	m_NewMaterialBone       = bone;
	m_NewMaterialSubMesh    = subMeshIndex;
	m_NewMaterialName[0]    = '\0';
	m_bNewMaterialRequested = true;
}

void ModelEditor::DrawNewMaterialPopup()
{
	constexpr const char* kNewMaterialPopup = "New Material";
	if( m_bNewMaterialRequested )
	{
		m_bNewMaterialRequested = false;
		ImGui::OpenPopup( kNewMaterialPopup );
	}

	if( ImGui::BeginPopupModal( kNewMaterialPopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		ImGui::TextDisabled( "Saved as materials/<name>.mtl in %s, the model's folder", AssetFolders::GetName( m_Model.GetFolder() ).c_str() );
		if( DrawNamePrompt( "Create", m_NewMaterialName, sizeof( m_NewMaterialName ) ) )
		{
			CreateMaterial( m_NewMaterialName, m_NewMaterialBone, m_NewMaterialSubMesh );
		}
		ImGui::EndPopup();
	}
}

bool ModelEditor::CreateMaterial( const std::string& name, int bone, int subMeshIndex )
{
	// Note: .mtl names end at a space, and a name the model can already find would hide the other one
	ResourceManager&               manager = App::GetSession().GetResourceManager();
	const std::vector<std::string> taken   = GetMaterialChoices( m_Model.GetDrawData() );
	if( name.empty() || name.find_first_of( " \t" ) != std::string::npos || std::find( taken.begin(), taken.end(), name ) != taken.end() || manager.FindResource<Material>( name ) != nullptr || m_Model.GetFolder().empty() )
	{
		GAIA_ERROR( "Model Editor: can't make a material called {}, the name is taken, has spaces, or there is no assets folder", name );
		return false;
	}

	const std::filesystem::path folder = std::filesystem::path( m_Model.GetFolder() ) / "materials";
	const std::filesystem::path path   = folder / ( name + ".mtl" );
	std::error_code             error;
	std::filesystem::create_directories( folder, error );
	if( std::filesystem::exists( path ) )
	{
		GAIA_ERROR( "Model Editor: {} is already there", path.string() );
		return false;
	}

	MaterialData material;
	material.name = name;
	if( !Material::WriteMtl( path.string(), { material } ) || manager.AddFile( path.string() ).empty() )
		return false;

	const std::string libraryFile = name + ".mtl";
	const int         meshIndex   = m_Model.GetBoneMesh( bone );
	const bool        bApplied    = ApplyEdit( "New Material", [&]( ModelAsset& asset ) {
		if( std::find( asset.materialLibraries.begin(), asset.materialLibraries.end(), libraryFile ) == asset.materialLibraries.end() )
		{
			asset.materialLibraries.push_back( libraryFile );
		}
		if( meshIndex >= 0 && subMeshIndex >= 0 )
		{
			ModelOperations::SetMaterialSlot( asset.meshes[meshIndex].geometry, static_cast<u64>( subMeshIndex ), name );
		}
		return true;
	} );
	if( !bApplied )
		return false;

	GAIA_INFO( "Model Editor: made material {} in {}", name, path.string() );
	SelectBone( bone );
	m_SelectedSubMesh = -1;
	ClearElementSelection();
	RequestMaterialEdit( name );
	return true;
}
void ModelEditor::DrawInspector()
{
	const bool bVisible = ImGui::Begin( kInspectorWindow );

	// Note: The Inspector is the tab shown first, rather than the Asset tab docked beside it
	if( m_bShowInspectorTab && ImGui::IsWindowDocked() )
	{
		ImGui::SetWindowFocus();
		m_bShowInspectorTab = false;
	}

	if( bVisible )
	{
		if( m_Model.IsEmpty() )
		{
			ImGui::TextDisabled( "No model" );
		}
		else
		{
			// Note: Each section gets its own ID scope, so the same label can show in two of them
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
	}
	ImGui::End();
}

void ModelEditor::DrawSelectionProperties()
{
	static const PolygonMesh kNoGeometry;
	const PolygonMesh&       mesh      = GetSelectedGeometry() != nullptr ? *GetSelectedGeometry() : kNoGeometry;
	const ModelAsset&        asset     = m_Model.GetAsset();
	const int                meshIndex = m_Model.GetBoneMesh( m_SelectedBone );
	const char*              title     = nullptr;
	if( HasElementSelection() )
	{
		title = ModelSelection::GetModeName( m_SelectionMode );
	}
	else if( m_SelectedBone >= 0 )
	{
		title = m_SelectedSubMesh >= 0 ? "Sub-mesh" : ( meshIndex >= 0 ? "Mesh" : ( asset.bones[m_SelectedBone].bJoint ? "Bone" : "Group" ) );
	}
	else
	{
		ShowWrappedNote( "Nothing selected. Click the model or a row of the Model panel, the Asset tab has the whole model's tools" );
		return;
	}

	PushGrayHeaders();
	const bool bOpen = ImGui::CollapsingHeader( title, ImGuiTreeNodeFlags_DefaultOpen );
	PopGrayHeaders();
	if( !bOpen )
		return;

	if( !m_OtherSelectedBones.empty() )
	{
		ImGui::TextDisabled( "%llu selected, this is the last one picked", static_cast<unsigned long long>( m_OtherSelectedBones.size() + 1 ) );
	}

	// Note: Elements of several meshes only show how many
	if( !m_OtherElements.empty() )
	{
		u64 count = 0;
		for( const auto& [elementBone, elements] : GetElementMeshes() )
		{
			count += elements.vertices.size() + elements.edges.size() + elements.faces.size();
		}
		ImGui::Text( "%llu selected in %llu meshes, %llu vertices", static_cast<unsigned long long>( count ), static_cast<unsigned long long>( m_OtherElements.size() + 1 ), static_cast<unsigned long long>( CountSelectedPositions() ) );
		return;
	}

	// Note: In the bone's own space, before the pending transform. Several elements only show how many
	if( m_SelectedVertices.size() == 1 )
	{
		const u32   vertex   = m_SelectedVertices[0];
		const Vec3& position = mesh.positions[vertex];
		ImGui::Text( "Vertex %u", vertex );
		ImGui::Text( "Position %.4f, %.4f, %.4f", position.x, position.y, position.z );
		ImGui::Text( "In %u faces", ModelSelection::CountFacesAtVertex( mesh, vertex ) );

		if( !asset.meshes[meshIndex].skin.IsEmpty() && vertex < mesh.weights.size() )
		{
			ImGui::Text( "Moved by %llu bones", static_cast<unsigned long long>( mesh.weights[vertex].size() ) );
		}
		return;
	}

	if( m_SelectedEdges.size() == 1 )
	{
		const PolygonEdge& edge  = m_SelectedEdges[0];
		const Vec3         along = mesh.positions[edge.b] - mesh.positions[edge.a];
		ImGui::Text( "Edge between vertices %u and %u", edge.a, edge.b );
		ImGui::Text( "Length %.4f", along.Length() );
		return;
	}

	if( m_SelectedFaces.size() == 1 )
	{
		const Polygon& polygon = mesh.polygons[m_SelectedFaces[0]];
		ImGui::Text( "Face %u", m_SelectedFaces[0] );
		ImGui::Text( "%u vertices, %u triangles", polygon.vertexCount, polygon.vertexCount - 2 );
		ImGui::Text( "Material %s", GetSlotLabel( polygon.materialSlot ) );
		ImGui::SameLine();
		if( ImGui::SmallButton( "Edit" ) )
		{
			RequestMaterialEdit( polygon.materialSlot );
		}
		ShowTooltip( "Opens the face's material to change its colors and textures" );
		return;
	}

	if( HasElementSelection() )
	{
		const u64 count = m_SelectedVertices.size() + m_SelectedEdges.size() + m_SelectedFaces.size();
		ImGui::Text( "%llu selected, %llu vertices", static_cast<unsigned long long>( count ), static_cast<unsigned long long>( GetSelectedPositions().size() ) );
		return;
	}
	static const MeshData kNoMesh;
	const int             bone     = m_SelectedBone;
	const MeshData&       meshData = meshIndex >= 0 ? *GetDrawMesh( bone ) : kNoMesh;
	if( m_SelectedSubMesh >= 0 )
	{
		const SubMeshData& subMesh = meshData.subMeshes[m_SelectedSubMesh];
		ImGui::Text( "In mesh %s", meshData.name.empty() ? "(unnamed)" : meshData.name.c_str() );
		ImGui::Text( "%u triangles", subMesh.indexCount / 3 );

		const float buttonsWidth = ImGui::CalcTextSize( "Edit New" ).x + ImGui::GetStyle().FramePadding.x * 4.0f + ImGui::GetStyle().ItemSpacing.x * 2.0f;
		ImGui::SetNextItemWidth( Max( ImGui::GetContentRegionAvail().x - buttonsWidth - ImGui::CalcTextSize( "Material" ).x - ImGui::GetStyle().ItemInnerSpacing.x, 60.0f ) );
		const bool bMaterialOpen = ImGui::BeginCombo( "##Material", GetSlotLabel( subMesh.materialSlot ) );
		ShowTooltip( "Draws the sub-mesh with another of the model's materials or its .mtl libraries'. It joins a sub-mesh of the same mesh that already uses it" );
		if( bMaterialOpen )
		{
			DrawMaterialChoices( bone, m_SelectedSubMesh );
			ImGui::EndCombo();
		}
		ImGui::SameLine();
		if( ImGui::Button( "Edit" ) )
		{
			RequestMaterialEdit( subMesh.materialSlot );
		}
		ShowTooltip( "Opens the material to change its colors and textures" );
		ImGui::SameLine();
		if( ImGui::Button( "New" ) )
		{
			RequestNewMaterial( bone, m_SelectedSubMesh );
		}
		ShowTooltip( "Makes a new material in the project's materials folder, in a .mtl of its own, and gives it to the sub-mesh" );
		ImGui::SameLine();
		ImGui::TextUnformatted( "Material" );
		return;
	}

	// Note: Starts from the bone's name whenever another one is selected or it is renamed elsewhere
	if( m_BoneNameIndex != bone )
	{
		m_BoneNameIndex = bone;
		std::strncpy( m_BoneName, asset.skeleton.bones[bone].name.c_str(), sizeof( m_BoneName ) - 1 );
		m_BoneName[sizeof( m_BoneName ) - 1] = '\0';
	}

	Inspector::PropertyLabel( "Name" );
	ImGui::InputText( "##Name", m_BoneName, sizeof( m_BoneName ) );
	ShowTooltip( "Renames it once you press Enter or click away, double-clicking its row in the Model panel and the row's menu rename it too" );
	if( ImGui::IsItemDeactivatedAfterEdit() )
	{
		RenameBone( bone, m_BoneName );
	}
	if( meshIndex >= 0 )
	{
		ImGui::Text( "%llu sub-meshes, %llu triangles", static_cast<unsigned long long>( meshData.subMeshes.size() ), static_cast<unsigned long long>( GetMeshTriangleCount( meshData ) ) );
		DrawPrimitiveProperties( bone );
		const ModelAsset::Skin& skin = asset.meshes[meshIndex].skin;
		if( !skin.IsEmpty() )
		{
			ImGui::Text( "Skinned to %llu bones", static_cast<unsigned long long>( skin.bones.size() ) );
		}
	}

	u64 movedVertices = 0;
	u64 movedMeshes   = 0;
	for( const ModelAsset::Mesh& skinned : asset.meshes )
	{
		for( u32 skinBone = 0; skinBone < skinned.skin.bones.size(); ++skinBone )
		{
			if( skinned.skin.bones[skinBone].bone != static_cast<u32>( bone ) )
				continue;

			++movedMeshes;
			for( const std::vector<VertexWeight>& weights : skinned.geometry.weights )
			{
				movedVertices += std::any_of( weights.begin(), weights.end(), [skinBone]( const VertexWeight& weight ) { return weight.bone == skinBone && weight.weight > 0.0f; } ) ? 1 : 0;
			}
		}
	}
	if( movedMeshes > 0 )
	{
		ImGui::Text( "Moves %llu vertices of %llu meshes", static_cast<unsigned long long>( movedVertices ), static_cast<unsigned long long>( movedMeshes ) );
	}
	if( asset.bones[bone].bBound )
	{
		ImGui::TextDisabled( "In the bind pose" );
	}
}

void ModelEditor::DrawPrimitiveProperties( int bone )
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	if( meshIndex < 0 )
		return;

	PrimitiveParameters parameters = m_Model.GetAsset().meshStates[meshIndex].primitive;
	if( parameters.shape == PrimitiveShape::None )
		return;

	// Note: Like 3ds Max's parametric objects. Changes while dragging are one undo step
	const char* name = PolygonPrimitives::GetName( parameters.shape );
	ImGui::SeparatorText( name );
	bool bChanged   = false;
	auto editLength = [&bChanged]( const char* label, float& value, const char* tooltip ) {
		Inspector::PropertyLabel( label );
		const std::string id = std::string( "##" ) + label;
		bChanged |= ImGui::DragFloat( id.c_str(), &value, 0.01f, 0.001f, 1000.0f, "%.3f", ImGuiSliderFlags_AlwaysClamp );
		ShowTooltip( tooltip );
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
		break;
	case PrimitiveShape::UVSphere:
		editLength( "Radius", parameters.radius, "From the center to the surface" );
		editCount( "Segments", parameters.segments, 3, "Faces around the equator" );
		editCount( "Rings", parameters.rings, 2, "Bands of faces from pole to pole" );
		break;
	case PrimitiveShape::Cylinder:
		editLength( "Radius", parameters.radius, "From the axis to the sides" );
		editLength( "Depth", parameters.depth, "From one cap to the other, along Y" );
		editCount( "Sides", parameters.segments, 3, "Vertices around each cap" );
		editCount( "Height segments", parameters.rings, 1, "Bands of faces along the sides, each a loop that can be scaled on its own" );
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
	m_Model.UpdateLiveEdit( [index, &parameters]( EditableModelAsset& asset ) { asset.SetPrimitive( index, parameters ); } );
	ClampSelection();
	ShowModel();
}

void ModelEditor::DrawSelectionOperations()
{
	// Note: Vertices and edges only move, which Transform does
	const std::vector<std::pair<int, ElementSelection>> elementMeshes = GetElementMeshes();
	const bool bFace = std::any_of( elementMeshes.begin(), elementMeshes.end(), []( const auto& entry ) { return !entry.second.faces.empty(); } );
	const bool bSubMesh = !HasElementSelection() && m_SelectedBone >= 0 && m_SelectedSubMesh >= 0;
	const bool bMesh    = !HasElementSelection() && m_SelectedBone >= 0 && m_SelectedSubMesh < 0;
	if( !bFace && !bSubMesh && !bMesh )
		return;

	PushGrayHeaders();
	const bool bOpen = ImGui::CollapsingHeader( "Operations", ImGuiTreeNodeFlags_DefaultOpen );
	PopGrayHeaders();
	if( !bOpen )
		return;

	if( bFace )
	{
		Inspector::EditSlider( "Flat angle", m_FlatAngle, 0.0f, 45.0f, "%.1f deg" );
		ShowTooltip( "How much neighboring faces may bend and still count as flat, for merging them" );

		// Note: The joined polygons stay selected
		if( ToolButton( "Merge flat neighbors", "Joins the selected faces with the neighbors that lie flat against them into convex polygons, like Blender's Limited Dissolve. Not across UV seams, mirrored textures or materials. Joined faces are smoothed again with the Auto Smooth angle" ) )
		{
			ApplyToEachMesh( [this] {
				const std::vector<u32> faces          = m_SelectedFaces;
				const float            angle          = m_FlatAngle;
				const float            smoothingAngle = m_AutoSmoothAngle;
				std::vector<u32>       joined;
				if( !faces.empty() && ApplyGeometryEdit( "Merge Flat Faces", m_SelectedBone, [&faces, angle, smoothingAngle, &joined]( PolygonMesh& mesh ) { return ModelOperations::MergeFlatFaces( mesh, angle, smoothingAngle, faces, &joined ) > 0; } ) && !joined.empty() )
				{
					m_SelectedFaces = joined;
					std::sort( m_SelectedFaces.begin(), m_SelectedFaces.end() );
				}
			} );
		}

		// Note: Every triangle a selected face is cut into stays selected
		bool bAnyPolygon = false;
		for( const auto& [bone, elements] : elementMeshes )
		{
			const PolygonMesh& geometry = *m_Model.GetBoneGeometry( bone );
			bAnyPolygon = bAnyPolygon || std::any_of( elements.faces.begin(), elements.faces.end(), [&geometry]( u32 face ) { return geometry.polygons[face].vertexCount > 3; } );
		}
		ImGui::BeginDisabled( !bAnyPolygon );
		if( ToolButton( "Triangulate", "Cuts the selected faces into triangles, like Blender's Triangulate Faces, the same way drawing already does, so nothing on screen moves" ) )
		{
			ApplyToEachMesh( [this] {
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
			} );
		}
		ImGui::EndDisabled();
	}

	// Note: For a part whose file normals are wrong while the rest are fine
	if( ( bMesh || bSubMesh ) && GetSelectedGeometry() != nullptr )
	{
		Inspector::EditSlider( "Smooth angle", m_AutoSmoothAngle, 0.0f, 180.0f, "%.0f deg" );
		ShowTooltip( "Faces meeting at up to this angle look smooth, sharper edges stay hard. 0 gives flat faces, 180 smooths everything. Shared with the Asset tab and the edits that smooth again" );
		if( ToolButton( "Auto Smooth", bMesh ? "Works out this mesh's normals from its faces with the smooth angle, replacing the ones it has, like Blender's Auto Smooth" : "Works out this sub-mesh's normals from its faces with the smooth angle, replacing the ones it has, like Blender's Auto Smooth" ) )
		{
			const float            angle    = m_AutoSmoothAngle;
			const std::vector<u32> polygons = ModelSelection::GetMeshPolygons( *GetSelectedGeometry(), m_SelectedSubMesh );
			ApplyGeometryEdit( "Auto Smooth", m_SelectedBone, [angle, &polygons]( PolygonMesh& mesh ) {
				ModelOperations::AutoSmooth( mesh, angle, polygons );
				return !polygons.empty();
			} );
		}

		// Note: Faces only join within one mesh and material, so this part's faces keep the merge in it
		ImGui::Separator();
		Inspector::EditSlider( "Flat angle", m_FlatAngle, 0.0f, 45.0f, "%.1f deg" );
		ShowTooltip( "How much neighboring faces may bend and still count as flat, for merging them" );
		if( ToolButton( "Merge flat faces", bMesh ? "Joins this mesh's neighboring faces that lie flat against each other into convex polygons, like Blender's Limited Dissolve. Not across UV seams, mirrored textures or materials. Joined faces are smoothed again with the smooth angle" : "Joins this sub-mesh's neighboring faces that lie flat against each other into convex polygons, like Blender's Limited Dissolve. Not across UV seams or mirrored textures. Joined faces are smoothed again with the smooth angle" ) )
		{
			const float            flatAngle      = m_FlatAngle;
			const float            smoothingAngle = m_AutoSmoothAngle;
			const std::vector<u32> polygons       = ModelSelection::GetMeshPolygons( *GetSelectedGeometry(), m_SelectedSubMesh );
			ApplyGeometryEdit( "Merge Flat Faces", m_SelectedBone, [flatAngle, smoothingAngle, &polygons]( PolygonMesh& mesh ) { return !polygons.empty() && ModelOperations::MergeFlatFaces( mesh, flatAngle, smoothingAngle, polygons ) > 0; } );
		}
	}

	if( bSubMesh )
	{
		const int bone         = m_SelectedBone;
		const int subMeshIndex = m_SelectedSubMesh;
		ImGui::BeginDisabled( GetDrawMesh( bone )->subMeshes.size() < 2 );
		if( ToolButton( "Split into its own mesh", "Moves the sub-mesh into a new mesh, on a bone of its own beside this one's. Needs at least two sub-meshes" ) )
		{
			SplitSubMesh( bone, subMeshIndex );
		}
		ImGui::EndDisabled();
	}

	if( bMesh )
	{
		const int   bone     = m_SelectedBone;
		const bool  bHasMesh = m_Model.GetBoneMesh( bone ) >= 0;
		const bool  bJoint   = m_Model.GetAsset().bones[bone].bJoint;
		const char* label    = bHasMesh ? "Delete mesh" : ( bJoint ? "Delete bone" : "Delete group" );
		const char* tooltip  = bHasMesh ? "Removes the mesh's faces, and the vertices only they used"
		                                : ( bJoint ? "Removes the bone, its children move up to its parent. The vertices it moved keep their other bones, their weights scaled back to a whole, and its animation goes"
		                                           : "Removes the group, its children move up to its parent" );
		if( ToolButton( label, tooltip ) )
		{
			DeleteBone( bone );
		}

		if( bJoint )
		{
			bool bDeform = m_Model.GetAsset().bones[bone].bDeform;
			if( ImGui::Checkbox( "Deform", &bDeform ) )
			{
				ApplyEdit( bDeform ? "Deform Bone" : "Don't Deform Bone", [bone, bDeform]( EditableModelAsset& edited ) {
					edited.bones[bone].bDeform = bDeform;
					return true;
				} );
			}
			ShowTooltip( "Like Blender's Deform: off leaves the bone out of Automatic Weights, like a root under the feet that only carries the rest. Weights it already has stay" );
		}

		// Note: Bones are added at rest, where the skeleton is shown as bound
		if( !bHasMesh )
		{
			ImGui::BeginDisabled( GetShownClip() != nullptr );
			if( ToolButton( "Add child bone", "Adds a bone under this one, carrying on the way it points, and selects it. Pick Rest in the Asset tab to add bones" ) )
			{
				AddBoneUnder( static_cast<u32>( bone ) );
			}
			ImGui::EndDisabled();
		}
	}
}

void ModelEditor::AddBoneUnder( u32 parent, const Vec3& rootPosition )
{
	const ModelAsset& asset       = m_Model.GetAsset();
	Matrix44          modelMatrix = MakeTranslation( rootPosition );
	if( parent < asset.GetBoneCount() )
	{
		// Note: As long as the parent's own bone, the way it points, or a tenth of a meter along its Y
		modelMatrix        = GetPosedObjectMatrix( parent );
		const Vec3 joint   = Vec3( modelMatrix.col[3] );
		const u32  grandpa = asset.skeleton.bones[parent].parent;
		const Vec3 parentY = Vec3( modelMatrix.col[1] );
		Vec3       along   = NormalizeSafe( parentY, Vec3::V_Up ) * Scalar( 0.1f );
		if( grandpa < asset.GetBoneCount() && asset.bones[grandpa].bJoint )
		{
			const Vec3 fromGrandpa = joint - Vec3( GetPosedObjectMatrix( grandpa ).col[3] );
			along                  = fromGrandpa.LengthSq() > eps_12 ? fromGrandpa : along;
		}
		modelMatrix.col[3] = Vec4( joint + along, 1.0f );
	}

	u32 added = ModelAsset::kNoIndex;
	if( ApplyEdit( "Add Bone", [parent, &modelMatrix, &added]( ModelAsset& edited ) {
		    added = ModelOperations::AddBone( edited, parent, modelMatrix );
		    return added != ModelAsset::kNoIndex;
	    } ) )
	{
		SelectBone( static_cast<int>( added ) );
		m_SelectedSubMesh = -1;
		ClearElementSelection();
		m_bRevealSelection = true;
	}
}

void ModelEditor::DrawAddMenuItems( const Vec3& position, const std::vector<Vec3>& face )
{
	// Note: Added with Blender's sizes, the Inspector changes them afterwards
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
		AddBoneUnder( ModelAsset::kNoIndex, position );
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
	// Note: The nearest triangle at the one pixel, hidden meshes hide nothing
	BoundingBox2D area;
	area.Add( Vec2( floorf( pixel.x ), floorf( pixel.y ) ) );
	area.Add( Vec2( floorf( pixel.x ) + 1.0f, floorf( pixel.y ) + 1.0f ) );
	const std::vector<u32>     seen    = BuildViewDepthMap( area ).GetSeenTriangles();
	const ModelAsset::Lookups& lookups = m_Model.GetLookups();
	m_ContextMesh                      = -1;
	if( !seen.empty() && seen[0] < lookups.triangleToPolygon.size() && !m_Model.GetAsset().meshStates[lookups.triangleToMesh[seen[0]]].bHidden )
	{
		m_ContextMesh    = static_cast<int>( lookups.triangleToMesh[seen[0]] );
		m_ContextPolygon = lookups.triangleToPolygon[seen[0]];
	}
}

std::vector<Vec3> ModelEditor::GetContextFaceCorners() const
{
	const EditableModelAsset& asset = m_Model.GetAsset();
	if( m_ContextMesh < 0 || m_ContextMesh >= static_cast<int>( asset.meshes.size() ) )
		return {};

	const PolygonMesh& mesh = asset.meshes[m_ContextMesh].geometry;
	if( m_ContextPolygon >= mesh.polygons.size() )
		return {};

	const Matrix44    matrix  = asset.GetMeshMatrix( static_cast<u32>( m_ContextMesh ) );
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
	// Note: Over the model like the selection, in orange beside its blue like Portal's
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

	// Note: The view matrix's third row is the camera's back, the plane's normal the axis closest to it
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
		const bool bJoint = m_SelectedBone >= 0 && m_Model.GetAsset().bones[m_SelectedBone].bJoint;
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
		const bool bFaces = std::any_of( elementMeshes.begin(), elementMeshes.end(), []( const auto& entry ) { return !entry.second.faces.empty(); } );
		const bool bPositions = std::any_of( elementMeshes.begin(), elementMeshes.end(), [this]( const auto& entry ) { return GetElementPositions( entry.first, entry.second ).size() >= 2; } );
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

		const ModelAsset& asset = m_Model.GetAsset();
		const bool bJoints = std::any_of( asset.bones.begin(), asset.bones.end(), []( const ModelAsset::BoneDetails& details ) { return details.bJoint; } );
		if( ImGui::BeginMenu( "Bind to Bone", bJoints && ( GetSelectedGeometry() != nullptr || !elementMeshes.empty() ) ) )
		{
			for( u32 bone = 0; bone < asset.GetBoneCount(); ++bone )
			{
				if( asset.bones[bone].bJoint && ImGui::MenuItem( asset.skeleton.bones[bone].name.c_str() ) )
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

	// Note: Highest first, so deleting one leaves the others' indices as they were
	if( m_EditorMode == EditorMode::Object )
	{
		std::vector<int> bones( m_OtherSelectedBones );
		bones.push_back( m_SelectedBone );
		std::sort( bones.begin(), bones.end(), std::greater<int>() );
		if( bones.size() == 1 )
		{
			DeleteBone( bones[0] );
			return;
		}
		if( !ApplyEdit( "Delete Selected", [&bones]( EditableModelAsset& asset ) {
			    bool bDeleted = false;
			    for( const int bone : bones )
			    {
				    bDeleted |= asset.DeleteBone( static_cast<u32>( bone ) );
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

	// Note: In every mesh with elements selected. Without a vertex, edge or face selected, the selected sub-mesh's faces go
	ApplyToEachMesh( [this] {
		const PolygonMesh* geometry = GetSelectedGeometry();
		if( geometry == nullptr || ( !HasElementSelection() && m_SelectedSubMesh < 0 ) )
			return;

		const std::vector<u32>         vertices = m_SelectedVertices;
		const std::vector<PolygonEdge> edges    = m_SelectedEdges;
		const std::vector<u32>         faces    = HasElementSelection() ? m_SelectedFaces : ModelSelection::GetMeshPolygons( *geometry, m_SelectedSubMesh );
		const char*                    label    = !vertices.empty() ? "Delete Vertices" : ( !edges.empty() ? "Delete Edges" : "Delete Faces" );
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

	// Note: Within each mesh. The positions are numbered again, so nothing stays selected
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

	// Note: Within each mesh, like MergeSelection nothing stays selected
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

	// Note: The faces keep their indices, so they stay selected for the gizmo to pull out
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
	const ModelAsset& asset = m_Model.GetAsset();
	if( m_EditorMode != EditorMode::Object || m_SelectedBone < 0 || !asset.bones[m_SelectedBone].bJoint )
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
	// Note: Not while a clip is shown, the bone is posed there
	const int meshIndex = m_Model.GetBoneMesh( m_SelectedBone );
	if( meshIndex < 0 || m_OtherSelectedBones.size() > 0 || GetShownClip() != nullptr )
		return false;

	const ModelAsset& asset = m_Model.GetAsset();
	return asset.meshes[meshIndex].skin.IsEmpty() && !asset.bones[m_SelectedBone].bBound;
}

void ModelEditor::SetPivot( const char* label, const std::function<Matrix44( const ModelAsset&, u32 )>& getPivot )
{
	if( !CanMovePivot() )
		return;

	const u32 meshIndex = static_cast<u32>( m_Model.GetBoneMesh( m_SelectedBone ) );
	ApplyEdit( label, [meshIndex, &getPivot]( EditableModelAsset& asset ) {
		const Matrix44 pivot = getPivot( asset, meshIndex );
		if( IsClose( pivot, asset.GetMeshMatrix( meshIndex ), 1e-6f ) || !ModelOperations::SetMeshPivot( asset, meshIndex, pivot ) )
			return false;

		asset.MakeEditable( meshIndex );
		return true;
	} );
}

void ModelEditor::PivotToSelection()
{
	// Note: The center of the active mesh's selected vertices, in the model's space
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
	SetPivot( "Pivot to Selection", [center]( const ModelAsset& asset, u32 meshIndex ) {
		const Matrix44 matrix = asset.GetMeshMatrix( meshIndex );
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
		SetPivot( "Pivot to Center", []( const ModelAsset& asset, u32 meshIndex ) { return ModelOperations::GetGeometryPivot( asset, meshIndex, false ); } );
	}
	ShowTooltip( "Puts the pivot at the middle of the mesh, keeping how it is turned" );
	if( ImGui::MenuItem( "Pivot to Bottom", nullptr, false, bCan ) )
	{
		SetPivot( "Pivot to Bottom", []( const ModelAsset& asset, u32 meshIndex ) { return ModelOperations::GetGeometryPivot( asset, meshIndex, true ); } );
	}
	ShowTooltip( "Puts the pivot at the middle of the mesh's bottom, along its own up, to turn it from there" );
	if( m_EditorMode == EditorMode::Edit && ImGui::MenuItem( "Pivot to Selection", nullptr, false, bCan && !GetSelectedPositions().empty() ) )
	{
		PivotToSelection();
	}
	ShowTooltip( "Puts the pivot at the middle of the active mesh's selected vertices, like the center of a sphere on top" );
}

bool ModelEditor::CanJoin() const
{
	return m_EditorMode == EditorMode::Object && m_Model.GetBoneMesh( m_SelectedBone ) >= 0 && std::any_of( m_OtherSelectedBones.begin(), m_OtherSelectedBones.end(), [this]( int bone ) { return m_Model.GetBoneMesh( bone ) >= 0; } );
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
	u32         joined   = ModelAsset::kNoIndex;
	u64         merged   = 0;
	u64         doubled  = 0;
	if( !ApplyEdit( bWeld ? "Join and Weld" : "Join", [&]( EditableModelAsset& asset ) {
		    joined = asset.JoinMeshes( target, sources );
		    if( joined == ModelAsset::kNoIndex )
			    return false;

		    if( bWeld )
		    {
			    PolygonMesh& geometry = asset.meshes[joined].geometry;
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

	SelectBone( static_cast<int>( m_Model.GetAsset().meshes[joined].bone ) );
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

	// Note: An ancestor of the active bone can't go under it, it is left out
	const u32              active   = static_cast<u32>( m_SelectedBone );
	const std::vector<int> children = m_OtherSelectedBones;
	ApplyEdit( "Parent", [active, &children]( ModelAsset& asset ) {
		bool bParented = false;
		for( const int child : children )
		{
			bParented |= ModelOperations::SetBoneParent( asset, static_cast<u32>( child ), active );
		}
		return bParented;
	} );
}

bool ModelEditor::CanClearParent() const
{
	if( m_EditorMode != EditorMode::Object )
		return false;

	const ModelAsset& asset = m_Model.GetAsset();
	auto              bHas  = [&asset]( int bone ) { return bone >= 0 && asset.skeleton.bones[bone].parent < asset.GetBoneCount(); };
	return bHas( m_SelectedBone ) || std::any_of( m_OtherSelectedBones.begin(), m_OtherSelectedBones.end(), bHas );
}

void ModelEditor::ClearParent()
{
	if( !CanClearParent() )
		return;

	std::vector<int> bones( m_OtherSelectedBones );
	bones.push_back( m_SelectedBone );
	ApplyEdit( "Clear Parent", [&bones]( ModelAsset& asset ) {
		bool bCleared = false;
		for( const int bone : bones )
		{
			bCleared |= ModelOperations::SetBoneParent( asset, static_cast<u32>( bone ), ModelAsset::kNoIndex );
		}
		return bCleared;
	} );
}

bool ModelEditor::CanSkinToActive() const
{
	return CanParentToActive() && m_Model.GetAsset().bones[m_SelectedBone].bJoint && std::any_of( m_OtherSelectedBones.begin(), m_OtherSelectedBones.end(), [this]( int bone ) { return m_Model.GetBoneMesh( bone ) >= 0; } );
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
	ApplyEdit( "Skin to Bone", [active, &meshes]( EditableModelAsset& asset ) {
		bool bSkinned = false;
		for( const int meshIndex : meshes )
		{
			std::vector<u32> positions( asset.meshes[meshIndex].geometry.positions.size() );
			for( u32 i = 0; i < positions.size(); ++i )
			{
				positions[i] = i;
			}
			if( ModelOperations::SetBoneWeight( asset, static_cast<u32>( meshIndex ), positions, active, 1.0f ) )
			{
				asset.MakeEditable( static_cast<u32>( meshIndex ) );
				bSkinned = true;
			}
		}
		return bSkinned;
	} );
}

bool ModelEditor::CanSetAutomaticWeights() const
{
	const ModelAsset& asset    = m_Model.GetAsset();
	auto              bIsMesh  = [this]( int bone ) { return bone >= 0 && m_Model.GetBoneMesh( bone ) >= 0; };
	const bool        bJoints  = std::any_of( asset.bones.begin(), asset.bones.end(), []( const ModelAsset::BoneDetails& details ) { return details.bJoint; } );
	return m_EditorMode == EditorMode::Object && bJoints && ( bIsMesh( m_SelectedBone ) || std::any_of( m_OtherSelectedBones.begin(), m_OtherSelectedBones.end(), bIsMesh ) );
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
	ApplyEdit( "Automatic Weights", [&meshes, blend]( EditableModelAsset& asset ) {
		bool bSkinned = false;
		for( const int meshIndex : meshes )
		{
			if( ModelOperations::SetAutomaticWeights( asset, static_cast<u32>( meshIndex ), blend ) )
			{
				asset.MakeEditable( static_cast<u32>( meshIndex ) );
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

	// Note: The selected joints, or every one with none selected
	const ModelAsset& asset = m_Model.GetAsset();
	std::vector<u32>  bones;
	for( u32 bone = 0; bone < asset.GetBoneCount(); ++bone )
	{
		if( asset.bones[bone].bJoint && IsBoneSelected( static_cast<int>( bone ) ) )
		{
			bones.push_back( bone );
		}
	}
	if( bones.empty() )
	{
		for( u32 bone = 0; bone < asset.GetBoneCount(); ++bone )
		{
			bones.push_back( bone );
		}
	}
	if( ApplyEdit( "Symmetrize Bones", [&bones]( ModelAsset& edited ) { return ModelOperations::SymmetrizeBones( edited, bones ) > 0; } ) )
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
			ApplyEdit( "Bind to Bone", [meshIndex, &positions, bone]( EditableModelAsset& asset ) { return SetWeightOf( asset, static_cast<u32>( meshIndex ), positions, bone, 1.0f ); } );
		}
	} );
}

void ModelEditor::AddPrimitive( PrimitiveShape shape, const Vec3& position, const std::vector<Vec3>& face )
{
	// Note: Named like Blender's, Sphere rather than UV Sphere
	// Note: The first one starts at the origin, where the grid is centered
	PrimitiveParameters parameters = PrimitiveParameters::Make( shape );
	const Matrix44      placement  = m_Model.IsEmpty() ? Matrix44() : face.size() >= 3 ? ModelOperations::PlaceOnFace( face, parameters ) : MakeTranslation( position );
	const char*         name       = shape == PrimitiveShape::UVSphere ? "Sphere" : PolygonPrimitives::GetName( shape );
	const bool                bWasEmpty  = m_Model.IsEmpty();
	const std::string         label      = std::string( "Add " ) + name;
	u32                       added      = ModelAsset::kNoIndex;
	if( !ApplyEdit( label, [name, &parameters, &placement, &added]( EditableModelAsset& edited ) {
		    added = edited.AddMesh( name, PolygonPrimitives::Make( parameters ), placement, parameters );
		    return added != ModelAsset::kNoIndex;
	    } ) )
		return;

	// Note: Edit mode stays, on the new mesh with all of it selected, like Blender's
	SelectBone( static_cast<int>( added ) );
	m_SelectedSubMesh = -1;
	ClearElementSelection();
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
	const ModelAsset&  asset    = m_Model.GetAsset();
	const bool         bBones   = std::any_of( asset.bones.begin(), asset.bones.end(), []( const ModelAsset::BoneDetails& details ) { return details.bJoint; } );
	if( geometry == nullptr || !bBones )
		return;

	// Todo: Weights of elements in several meshes
	const std::vector<u32> positions = GetSelectedPositions();
	if( positions.empty() || !m_OtherElements.empty() )
		return;

	PushGrayHeaders();
	const bool bOpen = ImGui::CollapsingHeader( "Weights", ImGuiTreeNodeFlags_DefaultOpen );
	PopGrayHeaders();
	if( !bOpen )
		return;

	const u32               meshIndex = static_cast<u32>( m_Model.GetBoneMesh( m_SelectedBone ) );
	const ModelAsset::Skin& skin      = asset.meshes[meshIndex].skin;
	std::vector<float>      totals( skin.bones.size(), 0.0f );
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
		if( totals[skinBone] <= 0.0f || bone >= asset.GetBoneCount() )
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
			m_Model.UpdateLiveEdit( [meshIndex, &positions, bone, weight]( EditableModelAsset& edited ) { SetWeightOf( edited, meshIndex, positions, bone, weight ); } );
		}
		ImGui::SameLine();
		if( ImGui::SmallButton( "x" ) )
		{
			ApplyEdit( "Remove Weight", [meshIndex, &positions, bone]( EditableModelAsset& edited ) { return SetWeightOf( edited, meshIndex, positions, bone, 0.0f ); } );
		}
		ShowTooltip( "Takes the bone off these vertices, the other bones make up the rest" );
		ImGui::SameLine();
		if( ImGui::Selectable( asset.skeleton.bones[bone].name.c_str(), static_cast<int>( bone ) == m_WeightBone ) )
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

	// Note: Like Blender's Assign
	ImGui::Separator();
	Inspector::EditSlider( "Weight", m_AssignWeight, 0.0f, 1.0f, "%.3f" );
	ShowTooltip( "What Assign gives the bone" );
	Inspector::PropertyLabel( "Assign to" );
	if( ImGui::BeginCombo( "##Assign to", "Pick a bone" ) )
	{
		for( u32 bone = 0; bone < asset.GetBoneCount(); ++bone )
		{
			if( !asset.bones[bone].bJoint )
				continue;

			ImGui::PushID( static_cast<int>( bone ) );
			if( ImGui::Selectable( asset.skeleton.bones[bone].name.c_str() ) )
			{
				const float weight = m_AssignWeight;
				ApplyEdit( "Assign Weight", [meshIndex, &positions, bone, weight]( EditableModelAsset& edited ) { return SetWeightOf( edited, meshIndex, positions, bone, weight ); } );
				m_WeightBone = static_cast<int>( bone );
			}
			ImGui::PopID();
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "Gives the selected vertices that bone at the weight, the other bones scaled to make up the rest. The mesh gets a skin when it has none" );

	if( ToolButton( "Normalize", "Scales each selected vertex's weights to add up to 1" ) )
	{
		ApplyEdit( "Normalize Weights", [meshIndex, &positions]( EditableModelAsset& edited ) {
			if( !ModelOperations::NormalizeWeights( edited, meshIndex, positions ) )
				return false;

			edited.MakeEditable( meshIndex );
			return true;
		} );
	}
}

void ModelEditor::DrawWeights( const Matrix44& transform )
{
	const ModelAsset& asset = m_Model.GetAsset();
	if( m_WeightBone < 0 || m_WeightBone >= static_cast<int>( asset.GetBoneCount() ) )
		return;

	// Note: A thousandth of the model's size out, so the overlay and the model don't fight
	const float lift = m_Model.GetDrawData().GetBoundingVolume().GetRadius() * 0.001f;

	for( u32 meshIndex = 0; meshIndex < asset.meshes.size(); ++meshIndex )
	{
		const ModelAsset::Mesh& skinned = asset.meshes[meshIndex];
		if( skinned.skin.IsEmpty() )
			continue;

		u32 bone = ModelAsset::kNoIndex;
		for( u32 i = 0; i < skinned.skin.bones.size(); ++i )
		{
			bone = skinned.skin.bones[i].bone == static_cast<u32>( m_WeightBone ) ? i : bone;
		}

		// Note: Posed like the skinning draws it, each bone's posed matrix taking the vertex from where it was bound, a
		// vertex without weights following its mesh's bone
		const PolygonMesh& mesh     = skinned.geometry;
		const Matrix44     matrix   = transform * asset.GetMeshMatrix( meshIndex );
		const bool         bPosed   = !m_Skeleton.IsEmpty();
		auto               placedAt = [&]( u32 position ) {
			const Vec3& point = mesh.positions[position];
			if( !bPosed )
				return TransformPoint( matrix, point );

			const std::vector<VertexWeight>* weights = position < mesh.weights.size() ? &mesh.weights[position] : nullptr;
			if( weights == nullptr || weights->empty() )
				return TransformPoint( transform * GetPosedObjectMatrix( skinned.bone ), point );

			Vec3 placed = Vec3::V_Zero;
			for( const VertexWeight& entry : *weights )
			{
				const ModelAsset::SkinBone& skinBone = skinned.skin.bones[entry.bone];
				placed += TransformPoint( transform * GetPosedObjectMatrix( skinBone.bone ) * skinBone.meshBindMatrix, point ) * Scalar( entry.weight );
			}
			return placed;
		};
		auto               weightAt = [&]( u32 position ) {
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
	PushGrayHeaders();
	const bool bOpen = ImGui::CollapsingHeader( "Transform", ImGuiTreeNodeFlags_DefaultOpen );
	PopGrayHeaders();
	if( !bOpen )
		return;

	if( MovesSelectedBone() )
	{
		DrawBoneTransformTools();
		return;
	}

	// Note: With nothing selected the pending transform only changes the model once applied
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

	// Note: Each change of a field is one undo step, kept once the field is let go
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
	// Note: In the file's units, as both are shown, so a bound bone shows where it was bound
	const ModelAsset& asset        = m_Model.GetAsset();
	const u32         bone         = static_cast<u32>( m_SelectedBone );
	const u32         parent       = asset.skeleton.bones[bone].parent;
	const Matrix44    parentObject = parent < asset.GetBoneCount() ? GetPosedObjectMatrix( parent ) : asset.skeleton.rootMatrix;
	ScaledTransform   local        = GetPosedLocal( bone );
	const bool        bReadOnly    = GetShownClip() != nullptr && !m_bAutoKey;

	if( IsTestPosing() )
	{
		ShowWrappedNote( "Posed for testing the weights, inside its parent. The rest pose doesn't change, Reset Pose in the Model panel puts it back" );
	}
	else if( GetShownClip() != nullptr )
	{
		const std::string note = bReadOnly ? std::string( "Where it is in the clip's pose, inside its parent. Turn Auto Key on in the Timeline to key it, or pick Rest to move it" )
		                                   : "Where it is in the clip's pose, inside its parent. Changing it keys it at frame " + std::to_string( GetCurrentFrame() ) + ", Auto Key";
		ShowWrappedNote( note.c_str() );
	}
	else if( asset.bones[bone].bBound )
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

	// Note: Each change of a field is one undo step, kept once the field is let go
	if( verb != nullptr )
	{
		MoveBones( { static_cast<u32>( m_SelectedBone ) }, { parentObject * GetMatrix44FromScaledTransform( local ) }, verb );
	}

	// Note: In meters, the model as it is drawn
	const Vec3 world = TransformPoint( GetMatrix44FromScaledTransform( GetPendingTransform() ) * GetPosedObjectMatrix( bone ), Vec3::V_Zero );
	ImGui::TextDisabled( "In the model at %.3f, %.3f, %.3f m", world.x, world.y, world.z );
}

void ModelEditor::DrawAssetPanel()
{
	if( ImGui::Begin( kAssetWindow ) )
	{
		if( m_Model.IsEmpty() )
		{
			ImGui::TextDisabled( "No model" );
		}
		else
		{
			DrawAssetTools();
		}
	}
	ImGui::End();
}

void ModelEditor::DrawColliderPanel()
{
	std::vector<std::string> selected;
	for( const ModelAsset::Mesh& mesh : m_Model.GetAsset().meshes )
	{
		if( IsBoneSelected( static_cast<int>( mesh.bone ) ) )
		{
			selected.push_back( mesh.name );
		}
	}
	m_ColliderPanel.Draw( selected );
}

std::optional<Vec3> ModelEditor::GetSurfacePoint( const PickResult& result, Vec2 pixel ) const
{
	const ModelData& data    = m_Model.GetDrawData();
	const Matrix44   pending = GetMatrix44FromScaledTransform( GetPendingTransform() );
	const Entity*    entity  = FindPreviewEntity( m_ModelId );
	const auto*      preview = entity != nullptr ? entity->GetComponent<PreviewModelComponent>() : nullptr;
	Vec3             origin;
	Vec3             direction;
	if( preview == nullptr || result.renderable != static_cast<const Renderable*>( preview ) || result.triangle >= data.GetTriangleCount() || !GetModelProjection( pending ).GetPixelRay( pixel, origin, direction ) )
		return std::nullopt;

	RayHit         hit;
	const u32*     corners = &data.indices[static_cast<u64>( result.triangle ) * 3];
	const Triangle triangle( data.positions[corners[0]], data.positions[corners[1]], data.positions[corners[2]] );
	return Raycast( Ray( origin, direction ), triangle, hit ) ? std::optional<Vec3>( hit.point ) : std::nullopt;
}

void ModelEditor::DrawAssetTools()
{
	ShowWrappedNote( "The whole model, whatever is selected" );

	auto bake = [this]( std::string_view label, const ScaledTransform& preset ) {
		const Matrix44 matrix = GetMatrix44FromScaledTransform( preset );
		ApplyEdit( label, [&matrix]( EditableModelAsset& asset ) {
			asset.Transform( matrix );
			return true;
		} );
	};

	ImGui::SeparatorText( "Pivot" );
	const BoundingBox  boundingVolume = m_Model.GetDrawData().GetBoundingVolume();
	const Vec3  center         = boundingVolume.GetCenter();
	const float buttonWidth    = ( ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x ) * 0.5f;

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

	// Note: A model in centimeters is 100 times too big for the engine's meters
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

	ImGui::SeparatorText( "Geometry" );

	// Note: Edits that change the surface smooth the polygons they touch with the angle too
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
	Inspector::EditSlider( "Flat angle", m_FlatAngle, 0.0f, 45.0f, "%.1f deg" );
	ShowTooltip( "How much neighboring faces may bend and still count as flat, for merging them" );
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
	ImGui::BeginDisabled( GetShownClip() != nullptr );
	if( ToolButton( "Add bone", "Adds a root bone at the model's origin and selects it, to move it and add bones under it. Pick Rest to add bones" ) )
	{
		AddBoneUnder( ModelAsset::kNoIndex );
	}
	ImGui::EndDisabled();

	DrawAnimationTools();
}

void ModelEditor::DrawAnimationTools()
{
	const ModelAsset& asset    = m_Model.GetAsset();
	const bool        bSkinned = std::any_of( asset.meshes.begin(), asset.meshes.end(), []( const ModelAsset::Mesh& mesh ) { return !mesh.skin.IsEmpty(); } );
	if( asset.animationLib.IsEmpty() && !bSkinned )
		return;

	ImGui::SeparatorText( "Animation" );
	ShowWrappedNote( "Clips are played and keyed in the Timeline along the bottom" );

	for( const ModelAsset::Mesh& mesh : asset.meshes )
	{
		if( !mesh.skin.IsEmpty() )
		{
			ImGui::Text( "Skin of %s, %llu bones", mesh.name.c_str(), static_cast<unsigned long long>( mesh.skin.bones.size() ) );
		}
	}
	for( const AnimationClip& clip : asset.animationLib.clips )
	{
		u64 channels = 0;
		u64 keys     = 0;
		for( const AnimationClip::Layer& layer : clip.layers )
		{
			channels += layer.channels.size();
			for( const AnimationClip::Channel& channel : layer.channels )
			{
				for( const std::optional<AnimationClip::Curve>& curve : channel.curves )
				{
					keys += curve.has_value() ? curve->keys.size() : 0;
				}
			}
		}
		ImGui::Text( "%s  %.2f s", clip.name.empty() ? "(unnamed clip)" : clip.name.c_str(), clip.GetLength() );
		ImGui::TextDisabled( "%llu layers, %llu animated values, %llu keys", static_cast<unsigned long long>( clip.layers.size() ), static_cast<unsigned long long>( channels ), static_cast<unsigned long long>( keys ) );
	}
}

double ModelEditor::GetTicksPerFrame() const
{
	return static_cast<double>( AnimationClip::kTicksPerSecond ) / m_Model.GetAsset().animationLib.frameRate;
}

int ModelEditor::GetCurrentFrame() const
{
	return static_cast<int>( std::lround( m_AnimationTime * m_Model.GetAsset().animationLib.frameRate ) );
}

i64 ModelEditor::GetCurrentKeyTime() const
{
	const AnimationClip* clip = GetShownClip();
	return ( clip != nullptr ? clip->start : 0 ) + std::llround( static_cast<double>( GetCurrentFrame() ) * GetTicksPerFrame() );
}

void ModelEditor::DrawTimeline()
{
	if( !ImGui::Begin( kTimelineWindow ) )
	{
		ImGui::End();
		return;
	}

	const ModelAsset& asset = m_Model.GetAsset();
	if( asset.animationLib.clips.empty() )
	{
		ImGui::TextDisabled( "The model has no animation clips" );
		ImGui::End();
		return;
	}

	const AnimationClip* shown = GetShownClip();
	ImGui::SetNextItemWidth( 160.0f );
	if( ImGui::BeginCombo( "##Clip", shown != nullptr ? shown->name.c_str() : "Rest" ) )
	{
		if( ImGui::Selectable( "Rest", shown == nullptr ) )
		{
			m_AnimationClip   = -1;
			m_bAnimationPlays = false;
		}
		for( int i = 0; i < static_cast<int>( asset.animationLib.clips.size() ); ++i )
		{
			ImGui::PushID( i );
			if( ImGui::Selectable( asset.animationLib.clips[i].name.empty() ? "(unnamed clip)" : asset.animationLib.clips[i].name.c_str(), i == m_AnimationClip ) && i != m_AnimationClip )
			{
				m_AnimationClip = i;
				m_AnimationTime = 0.0;
			}
			ImGui::PopID();
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "Rest shows the model as it is edited, its skeleton where it was bound. A clip poses the model and its skeleton. Picking and the selection's outlines stay at rest" );
	if( shown == nullptr )
	{
		ImGui::SameLine();
		ImGui::TextDisabled( "Pick a clip to play and key it" );
		ImGui::End();
		return;
	}

	const u64 clipIndex = static_cast<u64>( m_AnimationClip );
	const int endFrame  = static_cast<int>( std::lround( static_cast<double>( shown->stop - shown->start ) / GetTicksPerFrame() ) );
	ImGui::SameLine();
	if( EditorIcons::Button( "Play", m_bAnimationPlays ? EditorIcon::Pause : EditorIcon::Play, m_bAnimationPlays ? "Pause the clip" : "Play the clip" ) )
	{
		m_bAnimationPlays = !m_bAnimationPlays;
	}
	ImGui::SameLine();
	ImGui::TextUnformatted( "Loop" );
	ImGui::SameLine();
	ImGui::Checkbox( "##Loop", &m_bLoopAnimation );

	ImGui::SameLine();
	ImGui::TextUnformatted( "Frame" );
	ImGui::SameLine();
	int frame = GetCurrentFrame();
	// Note: Room for five digits beside the - and + buttons
	const ImGuiStyle& style = ImGui::GetStyle();
	ImGui::SetNextItemWidth( ImGui::CalcTextSize( "00000" ).x + style.FramePadding.x * 2.0f + ( ImGui::GetFrameHeight() + style.ItemInnerSpacing.x ) * 2.0f );
	if( ImGui::InputInt( "##Frame", &frame ) )
	{
		m_AnimationTime   = static_cast<double>( std::clamp( frame, 0, endFrame ) ) / asset.animationLib.frameRate;
		m_bAnimationPlays = false;
	}

	ImGui::SameLine();
	ImGui::TextUnformatted( "End" );
	ImGui::SameLine();
	// Note: The field keeps what is typed while it is in use
	if( !m_bEditingEndFrame )
	{
		m_EndFrameEdit = endFrame;
	}
	ImGui::SetNextItemWidth( ImGui::CalcTextSize( "00000" ).x + style.FramePadding.x * 2.0f );
	ImGui::InputInt( "##End", &m_EndFrameEdit, 0 );
	m_bEditingEndFrame = ImGui::IsItemActive();
	ShowTooltip( "The clip's last frame, set once you press Enter or click away. Keys after it stay but don't play" );
	if( ImGui::IsItemDeactivatedAfterEdit() && m_EndFrameEdit != endFrame && m_EndFrameEdit > 0 )
	{
		const i64 stop = shown->start + std::llround( static_cast<double>( m_EndFrameEdit ) * GetTicksPerFrame() );
		ApplyEdit( "Set Clip End", [clipIndex, stop]( ModelAsset& edited ) {
			edited.animationLib.clips[clipIndex].stop = stop;
			return true;
		} );
	}

	const u32  keyBone = m_SelectedBone >= 0 ? static_cast<u32>( m_SelectedBone ) : ModelAsset::kNoIndex;
	const i64  now     = GetCurrentKeyTime();
	const auto times   = ModelOperations::GetKeyTimes( *shown, keyBone );
	const bool bKeyNow = std::find( times.begin(), times.end(), now ) != times.end();

	ImGui::SameLine();
	ImGui::TextUnformatted( "Auto Key" );
	ImGui::SameLine();
	ImGui::Checkbox( "##AutoKey", &m_bAutoKey );
	ShowTooltip( "Moving, turning or scaling a bone or group while a clip is shown keys it at the current frame, only what changed" );
	ImGui::SameLine();
	ImGui::BeginDisabled( keyBone == ModelAsset::kNoIndex );
	if( ImGui::Button( "Key" ) )
	{
		const ScaledTransform local = GetPosedLocal( keyBone );
		ApplyEdit( "Set Key", [clipIndex, keyBone, now, &local]( ModelAsset& edited ) { return ModelOperations::KeyBoneTransform( edited, clipIndex, keyBone, now, local, true ); } );
	}
	ImGui::EndDisabled();
	ShowTooltip( "Keys the selected bone's position, rotation and scale at the current frame, as it is now" );
	ImGui::SameLine();
	ImGui::BeginDisabled( !bKeyNow );
	if( ImGui::Button( "Delete Key" ) )
	{
		ApplyEdit( "Delete Keys", [clipIndex, keyBone, now]( ModelAsset& edited ) { return ModelOperations::DeleteKeys( edited, clipIndex, keyBone, now ); } );
	}
	ImGui::EndDisabled();
	ShowTooltip( keyBone == ModelAsset::kNoIndex ? "Removes every bone's keys at the current frame" : "Removes the selected bone's keys at the current frame" );

	ImGui::SameLine();
	ImGui::TextDisabled( keyBone == ModelAsset::kNoIndex ? "Keys of every bone" : "Keys of %s", keyBone < asset.GetBoneCount() ? asset.skeleton.bones[keyBone].name.c_str() : "" );

	// Note: Like the docked tabs: a dark strip, the selected tab with the accent line over it
	const ImVec2 stripStart = ImGui::GetCursorScreenPos();
	ImGui::GetWindowDrawList()->AddRectFilled( stripStart, ImVec2( stripStart.x + ImGui::GetContentRegionAvail().x, stripStart.y + ImGui::GetFrameHeight() ), ImGui::GetColorU32( kColorStrip ) );
	if( ImGui::BeginTabBar( "##TimelineViews", ImGuiTabBarFlags_DrawSelectedOverline ) )
	{
		if( ImGui::BeginTabItem( "Keys" ) )
		{
			DrawKeyTrack( *shown, keyBone );
			ImGui::EndTabItem();
		}
		if( ImGui::BeginTabItem( "Curves" ) )
		{
			DrawCurvesTab( *shown );
			ImGui::EndTabItem();
		}
		ImGui::EndTabBar();
	}
	ImGui::End();
}

void ModelEditor::DrawKeyTrack( const AnimationClip& clip, u32 keyBone )
{
	const ModelAsset&      asset     = m_Model.GetAsset();
	const u64              clipIndex = static_cast<u64>( m_AnimationClip );
	const double           perFrame  = GetTicksPerFrame();
	const int              endFrame  = Max( 1, static_cast<int>( std::lround( static_cast<double>( clip.stop - clip.start ) / perFrame ) ) );
	const std::vector<i64> times     = ModelOperations::GetKeyTimes( clip, keyBone );

	// Note: Room at the ends for the keys there
	const float  padding = 10.0f;
	const ImVec2 origin  = ImGui::GetCursorScreenPos();
	const ImVec2 size( Max( ImGui::GetContentRegionAvail().x, 100.0f ), Max( ImGui::GetContentRegionAvail().y, 36.0f ) );
	ImGui::InvisibleButton( "##Track", size );
	const float left    = origin.x + padding;
	const float width   = size.x - padding * 2.0f;
	const float middleY = origin.y + size.y * 0.6f;
	auto        xOf     = [&]( double frame ) { return left + static_cast<float>( frame / endFrame ) * width; };
	auto        frameAt = [&]( float x ) { return std::clamp( static_cast<int>( std::lround( ( x - left ) / width * endFrame ) ), 0, endFrame ); };
	auto        frameOf = [&]( i64 time ) { return static_cast<double>( time - clip.start ) / perFrame; };

	// Note: The ruler and the time's line away from the keys always pick the frame, so it can be dragged off a key
	const float  radius      = 5.0f;
	const ImVec2 mouse       = ImGui::GetIO().MousePos;
	const float  mouseX      = mouse.x;
	const float  rulerBottom = origin.y + ImGui::GetFontSize() + 2.0f;
	const float  timeX       = xOf( m_AnimationTime * asset.animationLib.frameRate );
	if( ImGui::IsItemActivated() )
	{
		m_bDraggingKey       = false;
		const bool bOnRuler  = mouse.y <= rulerBottom;
		const bool bOnKeyRow = fabsf( mouse.y - middleY ) <= radius + 2.0f;
		const bool bOnTime   = fabsf( mouseX - timeX ) <= 4.0f && !bOnKeyRow;
		for( const i64 time : times )
		{
			if( !bOnRuler && !bOnTime && fabsf( xOf( frameOf( time ) ) - mouseX ) <= 6.0f && bOnKeyRow )
			{
				m_bDraggingKey   = true;
				m_DraggedKeyTime = time;
			}
		}
	}
	if( ImGui::IsItemActive() )
	{
		m_DragFrame       = frameAt( mouseX );
		m_bAnimationPlays = false;
		if( !m_bDraggingKey )
		{
			m_AnimationTime = static_cast<double>( m_DragFrame ) / asset.animationLib.frameRate;
		}
	}
	if( ImGui::IsItemDeactivated() && m_bDraggingKey )
	{
		m_bDraggingKey = false;
		const i64 from = m_DraggedKeyTime;
		const i64 to   = clip.start + std::llround( static_cast<double>( m_DragFrame ) * perFrame );
		ApplyEdit( "Move Keys", [clipIndex, keyBone, from, to]( ModelAsset& edited ) { return ModelOperations::MoveKeys( edited, clipIndex, keyBone, from, to ); } );
		m_AnimationTime = static_cast<double>( m_DragFrame ) / asset.animationLib.frameRate;
	}

	ImDrawList* drawList = ImGui::GetWindowDrawList();
	drawList->AddRectFilled( origin, ImVec2( origin.x + size.x, origin.y + size.y ), ImGui::GetColorU32( ImGuiCol_FrameBg ) );

	int step = 1;
	for( const int candidate : { 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000 } )
	{
		step = candidate;
		if( width / static_cast<float>( endFrame ) * static_cast<float>( candidate ) >= 40.0f )
			break;
	}
	for( int frame = 0; frame <= endFrame; frame += step )
	{
		const float x = xOf( frame );
		drawList->AddLine( ImVec2( x, origin.y ), ImVec2( x, origin.y + size.y ), ImGui::GetColorU32( ImGuiCol_Border ) );
		drawList->AddText( ImVec2( x + 2.0f, origin.y ), ImGui::GetColorU32( ImGuiCol_TextDisabled ), std::to_string( frame ).c_str() );
	}

	const i64 now     = GetCurrentKeyTime();
	auto      drawKey = [&]( float x, ImU32 color ) {
		drawList->AddQuadFilled( ImVec2( x, middleY - radius ), ImVec2( x + radius, middleY ), ImVec2( x, middleY + radius ), ImVec2( x - radius, middleY ), color );
	};
	for( const i64 time : times )
	{
		const bool bDragged = m_bDraggingKey && time == m_DraggedKeyTime && ImGui::IsItemActive();
		drawKey( xOf( frameOf( time ) ), bDragged ? ImGui::GetColorU32( ImGuiCol_TextDisabled ) : ( time == now ? ImGui::GetColorU32( kColorAccentBright ) : ImGui::GetColorU32( kColorTextBright ) ) );
	}
	if( m_bDraggingKey && ImGui::IsItemActive() )
	{
		drawKey( xOf( m_DragFrame ), ImGui::GetColorU32( kColorAccentBright ) );
	}

	DrawTimeHandle( origin.y, origin.y + size.y, timeX );
}

void ModelEditor::DrawTimeHandle( float top, float bottom, float x ) const
{
	ImDrawList*       drawList = ImGui::GetWindowDrawList();
	const std::string frame    = std::to_string( GetCurrentFrame() );
	const ImVec2      textSize = ImGui::CalcTextSize( frame.c_str() );
	const ImVec2      boxMin( x - textSize.x * 0.5f - 4.0f, top );
	const ImVec2      boxMax( x + textSize.x * 0.5f + 4.0f, top + textSize.y + 2.0f );
	drawList->AddLine( ImVec2( x, top ), ImVec2( x, bottom ), ImGui::GetColorU32( kColorAccentBright ), 2.0f );
	drawList->AddRectFilled( boxMin, boxMax, ImGui::GetColorU32( kColorAccentBright ), 2.0f );
	drawList->AddText( ImVec2( boxMin.x + 4.0f, top + 1.0f ), ImGui::GetColorU32( ImGuiCol_Text ), frame.c_str() );
}

void ModelEditor::EditSelectedCurve( const char* label, bool bLive, const std::function<bool( AnimationClip::Curve& )>& edit )
{
	const CurveRef ref       = m_SelectedCurve;
	const u64      clipIndex = static_cast<u64>( m_AnimationClip );
	auto           apply     = [ref, clipIndex, &edit]( ModelAsset& asset ) {
		AnimationClip::Curve* curve = clipIndex < asset.animationLib.clips.size() ? FindCurve( asset.animationLib.clips[clipIndex], ref ) : nullptr;
		return curve != nullptr && edit( *curve );
	};

	if( !bLive )
	{
		ApplyEdit( label, apply );
		return;
	}
	if( !m_Model.IsLiveEditing() )
	{
		m_Model.BeginLiveEdit( label );
	}
	m_Model.UpdateLiveEdit( [&apply]( ModelAsset& asset ) { apply( asset ); } );
}

void ModelEditor::DrawCurvesTab( const AnimationClip& shownClip )
{
	const AnimationClip* clip  = &shownClip;
	const ModelAsset&    asset = m_Model.GetAsset();
	if( m_SelectedBone < 0 || m_SelectedBone >= static_cast<int>( asset.GetBoneCount() ) )
	{
		ImGui::TextDisabled( "Select a bone or group to see its curves" );
		return;
	}

	// Note: Dropped when its curve or key is gone, or belongs to another bone
	const u32                   bone     = static_cast<u32>( m_SelectedBone );
	const AnimationClip::Curve* selected = FindCurve( *clip, m_SelectedCurve );
	if( selected == nullptr || clip->layers[m_SelectedCurve.layer].channels[m_SelectedCurve.channel].bone != bone )
	{
		m_SelectedCurve = CurveRef();
		m_SelectedKey   = -1;
	}
	else if( m_SelectedKey >= static_cast<int>( selected->keys.size() ) )
	{
		m_SelectedKey = -1;
	}

	const float listWidth = ImGui::GetFontSize() * 16.0f;
	if( ImGui::BeginChild( "##CurveList", ImVec2( listWidth, 0.0f ), ImGuiChildFlags_Borders ) )
	{
		DrawCurveList( *clip, bone );
		DrawSelectedKeyTools( *clip );
	}
	ImGui::EndChild();
	ImGui::SameLine();
	if( ImGui::BeginChild( "##CurveGraph", ImVec2( 0.0f, 0.0f ), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse ) )
	{
		DrawCurveGraph( *clip, bone );
	}
	ImGui::EndChild();
}

void ModelEditor::DrawCurveList( const AnimationClip& clip, u32 bone )
{
	const char* const kAxisLabels[3] = { "X", "Y", "Z" };

	bool bAny = false;
	for( int layer = 0; layer < static_cast<int>( clip.layers.size() ); ++layer )
	{
		const std::vector<AnimationClip::Channel>& channels = clip.layers[layer].channels;
		for( int channel = 0; channel < static_cast<int>( channels.size() ); ++channel )
		{
			const int property = static_cast<int>( channels[channel].target );
			if( channels[channel].bone != bone )
				continue;

			bAny = true;
			ImGui::TextDisabled( "%s", kCurveTargetLabels[property] );
			for( int axis = 0; axis < 3; ++axis )
			{
				const std::optional<AnimationClip::Curve>& curve = channels[channel].curves[axis];
				if( !curve.has_value() )
					continue;

				const CurveRef ref{ layer, channel, axis };
				ImGui::PushID( layer * 100000 + channel * 3 + axis );
				ImGui::Checkbox( "##Show", &m_ShowCurves[property][axis] );
				ShowTooltip( "Shows the curve in the graph" );
				ImGui::SameLine();
				ImGui::PushStyleColor( ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4( GetAxisColor( axis, true ) ) );
				const std::string label = std::string( kAxisLabels[axis] ) + "  " + std::to_string( curve->keys.size() ) + " keys";
				if( ImGui::Selectable( label.c_str(), ref == m_SelectedCurve ) )
				{
					m_SelectedCurve              = ref;
					m_SelectedKey                = -1;
					m_ShowCurves[property][axis] = true;
				}
				ImGui::PopStyleColor();
				ImGui::PopID();
			}
		}
	}
	if( !bAny )
	{
		ImGui::TextDisabled( "Nothing of it is animated. Move it with Auto Key on, or press Key in the Timeline" );
	}
}

void ModelEditor::DrawSelectedKeyTools( const AnimationClip& clip )
{
	const AnimationClip::Curve* curve = FindCurve( clip, m_SelectedCurve );
	if( curve == nullptr )
		return;

	ImGui::SeparatorText( "Key" );
	const double perFrame = GetTicksPerFrame();
	if( ImGui::Button( "Insert Key" ) )
	{
		const i64 time  = GetCurrentKeyTime();
		u64       added = 0;
		EditSelectedCurve( "Insert Key", false, [time, &added]( AnimationClip::Curve& edited ) {
			const u64 count = edited.keys.size();
			added           = edited.InsertKey( time );
			return edited.keys.size() != count;
		} );
		m_SelectedKey = static_cast<int>( added );
	}
	ShowTooltip( "Adds a key to the selected curve at the current frame, where the curve already is, so its shape stays" );
	ImGui::SameLine();
	ImGui::BeginDisabled( m_SelectedKey < 0 );
	if( ImGui::Button( "Delete" ) )
	{
		const u64 index = static_cast<u64>( m_SelectedKey );
		EditSelectedCurve( "Delete Key", false, [index]( AnimationClip::Curve& edited ) {
			edited.keys.erase( edited.keys.begin() + static_cast<i64>( index ) );
			return true;
		} );
		m_SelectedKey = -1;
	}
	ImGui::EndDisabled();
	ShowTooltip( "Removes the selected key" );

	if( m_SelectedKey < 0 )
	{
		ImGui::TextDisabled( "Click a key in the graph" );
		return;
	}

	// Note: Fields change the key as one undo step once let go
	const u64                 index = static_cast<u64>( m_SelectedKey );
	const AnimationClip::Key& key   = curve->keys[index];
	int                       frame = static_cast<int>( std::lround( static_cast<double>( key.time - clip.start ) / perFrame ) );
	float                     value = key.value;
	Inspector::PropertyLabel( "Frame" );
	if( ImGui::InputInt( "##Frame", &frame ) )
	{
		const i64 time = clip.start + std::llround( static_cast<double>( frame ) * perFrame );
		EditSelectedCurve( "Move Key", true, [index, time]( AnimationClip::Curve& edited ) { return edited.MoveKey( index, time, edited.keys[index].value ); } );
	}
	ShowTooltip( "Moves the key to another frame, between the keys either side" );
	Inspector::PropertyLabel( "Value" );
	if( ImGui::DragFloat( "##Value", &value, 0.01f ) )
	{
		EditSelectedCurve( "Set Key Value", true, [index, value]( AnimationClip::Curve& edited ) { return edited.MoveKey( index, edited.keys[index].time, value ); } );
	}

	static const char* kInterpolations[3] = { "Constant", "Linear", "Cubic" };
	static const i32   kFlags[3]          = { AnimationClip::Key::kConstant, AnimationClip::Key::kLinear, AnimationClip::Key::kCubic };
	const i32          interpolation      = curve->GetInterpolation( index );
	const int          current            = interpolation == AnimationClip::Key::kConstant ? 0 : ( interpolation == AnimationClip::Key::kLinear ? 1 : 2 );
	Inspector::PropertyLabel( "Leaves" );
	if( ImGui::BeginCombo( "##Leaves", kInterpolations[current] ) )
	{
		for( int i = 0; i < 3; ++i )
		{
			if( ImGui::Selectable( kInterpolations[i], i == current ) && i != current )
			{
				const i32 flags = kFlags[i];
				EditSelectedCurve( "Set Interpolation", false, [index, flags]( AnimationClip::Curve& edited ) {
					edited.SetInterpolation( index, flags );
					return true;
				} );
			}
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "How the curve goes on to the next key: holding the value, in a straight line, or a smooth curve following the slopes" );

	// Note: Together unless broken
	const bool bUser   = ( key.flags & AnimationClip::Key::kTangentUser ) != 0;
	const bool bBroken = ( key.flags & AnimationClip::Key::kTangentBreak ) != 0;
	ImGui::TextDisabled( bUser ? "Its own slopes" : "Slopes worked out from the keys around" );
	float arriving = static_cast<float>( curve->GetArrivingSlope( index ) );
	float leaving  = static_cast<float>( curve->GetLeavingSlope( index ) );
	Inspector::PropertyLabel( "In" );
	bool bSlopes = ImGui::DragFloat( "##In", &arriving, 0.05f );
	ShowTooltip( "The slope the curve arrives with, in value per second" );
	if( bSlopes && !bBroken )
	{
		leaving = arriving;
	}
	Inspector::PropertyLabel( "Out" );
	if( ImGui::DragFloat( "##Out", &leaving, 0.05f ) )
	{
		bSlopes  = true;
		arriving = bBroken ? arriving : leaving;
	}
	ShowTooltip( "The slope the curve leaves with, in value per second" );
	if( bSlopes )
	{
		EditSelectedCurve( "Set Slopes", true, [index, arriving, leaving]( AnimationClip::Curve& edited ) {
			edited.SetSlopes( index, arriving, leaving );
			return true;
		} );
	}

	bool bBreak = bBroken;
	Inspector::PropertyLabel( "Broken" );
	if( ImGui::Checkbox( "##Broken", &bBreak ) )
	{
		EditSelectedCurve( bBreak ? "Break Slopes" : "Join Slopes", false, [index, bBreak]( AnimationClip::Curve& edited ) {
			edited.keys[index].flags = bBreak ? edited.keys[index].flags | AnimationClip::Key::kTangentBreak : edited.keys[index].flags & ~AnimationClip::Key::kTangentBreak;
			return true;
		} );
	}
	ShowTooltip( "Lets the slopes in and out differ, so the curve can turn a vertex at the key" );
	ImGui::SameLine();
	ImGui::BeginDisabled( !bUser );
	if( ImGui::Button( "Auto" ) )
	{
		EditSelectedCurve( "Auto Slopes", false, [index]( AnimationClip::Curve& edited ) {
			edited.SetAutoSlopes( index );
			return true;
		} );
	}
	ImGui::EndDisabled();
	ShowTooltip( "Goes back to slopes worked out from the keys around" );
}

void ModelEditor::DrawCurveGraph( const AnimationClip& clip, u32 bone )
{
	const ModelAsset& asset    = m_Model.GetAsset();
	const double      perFrame = GetTicksPerFrame();
	const int         endFrame = Max( 1, static_cast<int>( std::lround( static_cast<double>( clip.stop - clip.start ) / perFrame ) ) );

	// Note: The selected one last, so it is drawn on top
	std::vector<std::pair<CurveRef, const AnimationClip::Curve*>> shown;
	for( int layer = 0; layer < static_cast<int>( clip.layers.size() ); ++layer )
	{
		for( int channel = 0; channel < static_cast<int>( clip.layers[layer].channels.size() ); ++channel )
		{
			const AnimationClip::Channel& animated = clip.layers[layer].channels[channel];
			const int                     property = static_cast<int>( animated.target );
			for( int axis = 0; animated.bone == bone && axis < 3; ++axis )
			{
				const CurveRef ref{ layer, channel, axis };
				if( animated.curves[axis].has_value() && m_ShowCurves[property][axis] && !( ref == m_SelectedCurve ) )
				{
					shown.push_back( { ref, &*animated.curves[axis] } );
				}
			}
		}
	}
	if( const AnimationClip::Curve* selected = FindCurve( clip, m_SelectedCurve ) )
	{
		shown.push_back( { m_SelectedCurve, selected } );
	}

	auto tickOf = [&]( double frame ) { return clip.start + std::llround( frame * perFrame ); };

	// Note: Kept still while something is dragged
	if( m_CurveDrag == CurveDrag::None )
	{
		float low  = FLT_MAX;
		float high = -FLT_MAX;
		for( const auto& [ref, curve] : shown )
		{
			for( int frame = 0; frame <= endFrame; ++frame )
			{
				const float value = curve->Sample( tickOf( frame ) );
				low               = Min( low, value );
				high              = Max( high, value );
			}
			for( const AnimationClip::Key& key : curve->keys )
			{
				low  = Min( low, key.value );
				high = Max( high, key.value );
			}
		}
		if( low > high )
		{
			low  = 0.0f;
			high = 1.0f;
		}
		const float margin = Max( ( high - low ) * 0.1f, 0.5f );
		m_CurveRangeMin    = low - margin;
		m_CurveRangeMax    = high + margin;
	}

	const ImVec2 origin = ImGui::GetCursorScreenPos();
	const ImVec2 size( Max( ImGui::GetContentRegionAvail().x, 100.0f ), Max( ImGui::GetContentRegionAvail().y, 60.0f ) );
	ImGui::InvisibleButton( "##Graph", size );
	const float left       = origin.x + ImGui::GetFontSize() * 4.0f;
	const float right      = origin.x + size.x - 10.0f;
	const float top        = origin.y + ImGui::GetFontSize() + 6.0f;
	const float bottom     = origin.y + size.y - 6.0f;
	const float range      = m_CurveRangeMax - m_CurveRangeMin;
	auto        xOf        = [&]( double frame ) { return left + static_cast<float>( frame / endFrame ) * ( right - left ); };
	auto        yOf        = [&]( float value ) { return bottom - ( value - m_CurveRangeMin ) / range * ( bottom - top ); };
	auto        frameAt    = [&]( float x ) { return static_cast<double>( x - left ) / ( right - left ) * endFrame; };
	auto        valueAt    = [&]( float y ) { return m_CurveRangeMin + ( bottom - y ) / ( bottom - top ) * range; };
	auto        frameOfKey = [&]( const AnimationClip::Key& key ) { return static_cast<double>( key.time - clip.start ) / perFrame; };

	const float pixelsPerSecond = ( right - left ) / static_cast<float>( endFrame / asset.animationLib.frameRate );
	const float pixelsPerValue  = ( bottom - top ) / range;
	auto        handleOf        = [&]( const ImVec2& at, double slope, float side ) {
		const ImVec2 along( pixelsPerSecond, -static_cast<float>( slope ) * pixelsPerValue );
		const float  length = sqrtf( along.x * along.x + along.y * along.y );
		return ImVec2( at.x + side * along.x / length * 40.0f, at.y + side * along.y / length * 40.0f );
	};

	const AnimationClip::Curve* selected   = FindCurve( clip, m_SelectedCurve );
	const bool                  bKey       = selected != nullptr && m_SelectedKey >= 0;
	const AnimationClip::Key*   key        = bKey ? &selected->keys[m_SelectedKey] : nullptr;
	const ImVec2                keyAt      = bKey ? ImVec2( xOf( frameOfKey( *key ) ), yOf( key->value ) ) : ImVec2();
	const bool                  bArriving  = bKey && m_SelectedKey > 0 && selected->GetInterpolation( m_SelectedKey - 1 ) == AnimationClip::Key::kCubic;
	const bool                  bLeaving   = bKey && m_SelectedKey + 1 < static_cast<int>( selected->keys.size() ) && selected->GetInterpolation( m_SelectedKey ) == AnimationClip::Key::kCubic;
	const ImVec2                arrivingAt = bArriving ? handleOf( keyAt, selected->GetArrivingSlope( m_SelectedKey ), -1.0f ) : ImVec2();
	const ImVec2                leavingAt  = bLeaving ? handleOf( keyAt, selected->GetLeavingSlope( m_SelectedKey ), 1.0f ) : ImVec2();

	// Note: The ruler along the top always picks the frame
	const ImVec2 mouse = ImGui::GetIO().MousePos;
	auto         near  = []( const ImVec2& a, const ImVec2& b, float distance ) { return fabsf( a.x - b.x ) <= distance && fabsf( a.y - b.y ) <= distance; };
	if( ImGui::IsItemActivated() )
	{
		m_CurveDrag = CurveDrag::Time;
		if( mouse.y < top )
		{
			m_CurveDrag = CurveDrag::Time;
		}
		else if( bArriving && near( mouse, arrivingAt, 7.0f ) )
		{
			m_CurveDrag = CurveDrag::ArrivingHandle;
		}
		else if( bLeaving && near( mouse, leavingAt, 7.0f ) )
		{
			m_CurveDrag = CurveDrag::LeavingHandle;
		}
		else
		{
			for( const auto& [ref, curve] : shown )
			{
				for( u64 i = 0; i < curve->keys.size(); ++i )
				{
					if( near( mouse, ImVec2( xOf( frameOfKey( curve->keys[i] ) ), yOf( curve->keys[i].value ) ), 6.0f ) )
					{
						m_SelectedCurve = ref;
						m_SelectedKey   = static_cast<int>( i );
						m_CurveDrag     = CurveDrag::Key;
					}
				}
			}
		}
	}

	if( ImGui::IsItemActive() )
	{
		m_bAnimationPlays = false;
		const int frame   = std::clamp( static_cast<int>( std::lround( frameAt( mouse.x ) ) ), 0, endFrame );
		if( m_CurveDrag == CurveDrag::Time )
		{
			m_AnimationTime = static_cast<double>( frame ) / asset.animationLib.frameRate;
		}
		else if( m_CurveDrag == CurveDrag::Key && m_SelectedKey >= 0 )
		{
			const u64   index = static_cast<u64>( m_SelectedKey );
			const i64   time  = tickOf( frame );
			const float value = valueAt( mouse.y );
			EditSelectedCurve( "Move Key", true, [index, time, value]( AnimationClip::Curve& edited ) { return edited.MoveKey( index, time, value ); } );
			m_AnimationTime = static_cast<double>( frame ) / asset.animationLib.frameRate;
		}
		else if( ( m_CurveDrag == CurveDrag::ArrivingHandle || m_CurveDrag == CurveDrag::LeavingHandle ) && bKey )
		{
			// Note: The handle stays on its own side of the key
			const bool  bArrivingSide = m_CurveDrag == CurveDrag::ArrivingHandle;
			const float across        = bArrivingSide ? Min( mouse.x - keyAt.x, -1.0f ) : Max( mouse.x - keyAt.x, 1.0f );
			const float slope         = ( keyAt.y - mouse.y ) / pixelsPerValue / ( across / pixelsPerSecond );
			const bool  bBroken       = ( key->flags & AnimationClip::Key::kTangentBreak ) != 0;
			const float arriving      = bArrivingSide || !bBroken ? slope : static_cast<float>( selected->GetArrivingSlope( m_SelectedKey ) );
			const float leaving       = !bArrivingSide || !bBroken ? slope : static_cast<float>( selected->GetLeavingSlope( m_SelectedKey ) );
			const u64   index         = static_cast<u64>( m_SelectedKey );
			EditSelectedCurve( "Set Slopes", true, [index, arriving, leaving]( AnimationClip::Curve& edited ) {
				edited.SetSlopes( index, arriving, leaving );
				return true;
			} );
		}
	}
	if( ImGui::IsItemDeactivated() )
	{
		m_CurveDrag = CurveDrag::None;
	}

	ImDrawList* drawList = ImGui::GetWindowDrawList();
	drawList->AddRectFilled( origin, ImVec2( origin.x + size.x, origin.y + size.y ), ImGui::GetColorU32( ImGuiCol_FrameBg ) );
	drawList->PushClipRect( origin, ImVec2( origin.x + size.x, origin.y + size.y ), true );

	int step = 1;
	for( const int candidate : { 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000 } )
	{
		step = candidate;
		if( ( right - left ) / static_cast<float>( endFrame ) * static_cast<float>( candidate ) >= 40.0f )
			break;
	}
	for( int frame = 0; frame <= endFrame; frame += step )
	{
		drawList->AddLine( ImVec2( xOf( frame ), top ), ImVec2( xOf( frame ), bottom ), ImGui::GetColorU32( ImGuiCol_Border ) );
		drawList->AddText( ImVec2( xOf( frame ) + 2.0f, origin.y + 2.0f ), ImGui::GetColorU32( ImGuiCol_TextDisabled ), std::to_string( frame ).c_str() );
	}
	for( int line = 0; line <= 4; ++line )
	{
		const float value     = m_CurveRangeMin + range * static_cast<float>( line ) / 4.0f;
		char        label[32] = {};
		std::snprintf( label, sizeof( label ), "%.3g", value );
		drawList->AddLine( ImVec2( left, yOf( value ) ), ImVec2( right, yOf( value ) ), ImGui::GetColorU32( ImGuiCol_Border ) );
		drawList->AddText( ImVec2( origin.x + 4.0f, yOf( value ) - ImGui::GetFontSize() * 0.5f ), ImGui::GetColorU32( ImGuiCol_TextDisabled ), label );
	}

	for( const auto& [ref, curve] : shown )
	{
		const bool          bSelected = ref == m_SelectedCurve;
		std::vector<ImVec2> points;
		for( float x = left; x <= right; x += 3.0f )
		{
			points.push_back( ImVec2( x, yOf( curve->Sample( tickOf( frameAt( x ) ) ) ) ) );
		}
		drawList->AddPolyline( points.data(), static_cast<int>( points.size() ), GetAxisColor( ref.axis, bSelected ), ImDrawFlags_None, bSelected ? 2.0f : 1.0f );
		for( u64 i = 0; i < curve->keys.size(); ++i )
		{
			const ImVec2 at( xOf( frameOfKey( curve->keys[i] ) ), yOf( curve->keys[i].value ) );
			const bool   bThisKey = bSelected && static_cast<int>( i ) == m_SelectedKey;
			drawList->AddRectFilled( ImVec2( at.x - 3.0f, at.y - 3.0f ), ImVec2( at.x + 3.0f, at.y + 3.0f ), bThisKey ? ImGui::GetColorU32( kColorAccentBright ) : GetAxisColor( ref.axis, bSelected ) );
		}
	}

	for( const auto& [bShow, at] : { std::pair<bool, ImVec2>{ bArriving, arrivingAt }, std::pair<bool, ImVec2>{ bLeaving, leavingAt } } )
	{
		if( !bShow )
			continue;
		drawList->AddLine( keyAt, at, ImGui::GetColorU32( kColorAccentBright ) );
		drawList->AddCircleFilled( at, 4.0f, ImGui::GetColorU32( kColorAccentBright ) );
	}

	DrawTimeHandle( origin.y, bottom, xOf( m_AnimationTime * asset.animationLib.frameRate ) );
	drawList->PopClipRect();
}

void ModelEditor::UpdateAnimation()
{
	// Note: An edit can drop the clip shown
	if( m_AnimationClip >= static_cast<int>( m_Model.GetAsset().animationLib.clips.size() ) )
	{
		m_AnimationClip   = -1;
		m_bAnimationPlays = false;
	}

	const ModelData&     data = m_Model.GetDrawData();
	const AnimationClip* clip = GetShownClip();
	if( clip == nullptr && IsTestPosing() )
	{
		PoseTestSkeleton();
	}
	else if( clip == nullptr || data.skeletonData.IsEmpty() || static_cast<u64>( m_AnimationClip ) >= data.animationLib.clips.size() )
	{
		m_Skeleton.Clear();
	}
	else
	{
		const double length = clip->GetLength();
		if( m_bAnimationPlays )
		{
			m_AnimationTime += static_cast<double>( Time::GetFrameTime() );
			if( m_AnimationTime > length )
			{
				if( m_bLoopAnimation && length > 0.0 )
				{
					m_AnimationTime = std::fmod( m_AnimationTime, length );
				}
				else
				{
					m_AnimationTime   = length;
					m_bAnimationPlays = false;
				}
			}
		}
		m_AnimationTime = std::clamp( m_AnimationTime, 0.0, length );

		// Note: The draw data's clips are copies of the asset's
		data.animationLib.Sample( &data.animationLib.clips[m_AnimationClip], m_AnimationTime, data.skeletonData, m_Skeleton );
		m_Skeleton.Pose( data.skeletonData );
	}

	// Note: The preview builds its pose from the skeleton when it is drawn
	if( Entity* modelEntity = FindPreviewEntity( m_ModelId ) )
	{
		if( PreviewModelComponent* preview = modelEntity->GetComponent<PreviewModelComponent>() )
		{
			preview->SetSkeleton( &m_Skeleton );

			// Note: The draw data has a mesh per asset mesh, in order
			const ModelData&  drawData = m_Model.GetDrawData();
			std::vector<bool> bHidden;
			for( u64 meshIndex = 0; meshIndex < drawData.meshes.size() && meshIndex < m_Model.GetAsset().meshes.size(); ++meshIndex )
			{
				bHidden.insert( bHidden.end(), drawData.meshes[meshIndex].subMeshes.size(), m_Model.GetAsset().meshStates[meshIndex].bHidden );
			}
			preview->SetHiddenSubMeshes( std::move( bHidden ) );
		}
	}
}

bool ModelEditor::IsTestPosing() const
{
	// Note: Edit mode shows the mesh at rest, where its vertices are, the pose waits for Object mode
	return m_bTestPose && m_EditorMode == EditorMode::Object && GetShownClip() == nullptr && !m_Model.GetDrawData().skeletonData.IsEmpty();
}

void ModelEditor::PoseTestSkeleton()
{
	// Note: Starts from the rest pose as drawn, a bound bone where it was bound, again whenever the bones change
	const SkeletonData& data  = m_Model.GetDrawData().skeletonData;
	const u32           count = static_cast<u32>( data.GetBoneCount() );
	if( m_TestPose.size() != count )
	{
		ResetTestPose();
	}
	m_Skeleton.ResetLocals( data );
	for( u32 bone = 0; bone < count; ++bone )
	{
		m_Skeleton.SetLocalTransform( bone, m_TestPose[bone] );
	}
	m_Skeleton.Pose( data );
}

void ModelEditor::ResetTestPose()
{
	m_Skeleton.Clear();
	m_TestPose.clear();
	for( u32 bone = 0; bone < m_Model.GetDrawData().skeletonData.GetBoneCount(); ++bone )
	{
		m_TestPose.push_back( GetPosedLocal( bone ) );
	}
}

void ModelEditor::SetTestPose( bool bOn )
{
	m_bTestPose = bOn;
	m_bPoseDragging = false;
	ResetTestPose();
	if( bOn )
	{
		m_bDrawSkeleton = true;
	}
}

const AnimationClip* ModelEditor::GetShownClip() const
{
	const ModelAsset& asset = m_Model.GetAsset();
	return m_AnimationClip >= 0 && m_AnimationClip < static_cast<int>( asset.animationLib.clips.size() ) ? &asset.animationLib.clips[m_AnimationClip] : nullptr;
}

Matrix44 ModelEditor::GetPosedObjectMatrix( u32 bone ) const
{
	if( bone < m_Skeleton.GetBoneCount() )
		return m_Skeleton.GetObjectMatrix( bone );

	// Note: At rest a skinned model is drawn as bound, so its bones are shown where they were bound too
	const ModelAsset& asset = m_Model.GetAsset();
	if( bone < asset.GetBoneCount() && asset.bones[bone].bBound )
		return asset.skeleton.rootMatrix * asset.bones[bone].bindMatrix;

	return asset.GetBoneMatrix( bone );
}

ScaledTransform ModelEditor::GetPosedLocal( u32 bone ) const
{
	if( bone < m_Skeleton.GetBoneCount() )
		return m_Skeleton.GetLocalTransform( bone );

	const ModelAsset& asset        = m_Model.GetAsset();
	const u32         parent       = bone < asset.GetBoneCount() ? asset.skeleton.bones[bone].parent : ModelAsset::kNoIndex;
	const Matrix44    parentObject = parent < asset.GetBoneCount() ? GetPosedObjectMatrix( parent ) : asset.skeleton.rootMatrix;

	// Note: Inside a parent squashed flat, the bone's own transform
	if( !parentObject.IsInvertible() )
		return bone < asset.GetBoneCount() ? asset.skeleton.bones[bone].defaultTransform : ScaledTransform();

	return GetScaledTransformFromMatrix44( Inverse( parentObject ) * GetPosedObjectMatrix( bone ) );
}

void ModelEditor::DrawStatistics()
{
	if( ImGui::Begin( kStatisticsWindow ) )
	{
		const ModelData& data = m_Model.GetDrawData();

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

		// Note: Counted as Blender does, the GPU draws more vertices where vertices differ in normal or UV
		const ModelAsset& asset         = m_Model.GetAsset();
		u64               positionCount = 0;
		u64               polygonCount  = 0;
		for( const ModelAsset::Mesh& mesh : asset.meshes )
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
	ImGui::End();
}

void ModelEditor::ShowMissingFiles( const std::string& path )
{
	if( m_MissingFilesOf != path )
	{
		m_MissingFilesOf = path;
		m_MissingFiles   = AssetFolders::FindMissingFiles( App::GetSession().GetResourceManager(), m_Model.GetAsset(), IsObj( path ), m_FileFolder );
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
		// Note: Starts from the model's name, Export from the one it was imported or last exported as
		m_NameAction                 = std::exchange( m_NameRequest, NameAction::None );
		const std::string start      = m_NameAction == NameAction::Export && !m_Model.GetExportPath().empty() ? std::filesystem::path( m_Model.GetExportPath() ).filename().string() : m_Model.GetName();
		std::strncpy( m_FileName, start.c_str(), sizeof( m_FileName ) - 1 );
		m_FileName[sizeof( m_FileName ) - 1] = '\0';

		const std::string exported = App::GetSession().GetResourceManager().FindFolder( m_Model.GetExportPath() );
		m_FileFolder               = m_NameAction == NameAction::Export && !exported.empty() ? exported : m_Model.GetFolder();
		m_MissingFilesOf.clear();
		ImGui::OpenPopup( "###File Name" );
	}

	const bool        bSaving = m_NameAction == NameAction::SaveAs;
	const std::string title   = std::string( bSaving ? "Save Model As" : "Export Model" ) + "###File Name";
	if( !ImGui::BeginPopupModal( title.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
		return;

	ImGui::TextDisabled( bSaving ? "A .gmodel in the folder's models" : "An .obj or .fbx in the folder's models, .fbx without an extension" );
	AssetFolders::DrawPicker( m_FileFolder );

	// Note: Writing over a file replaces it, which undo can't bring back
	const std::string path = GetModelPath( m_FileFolder, m_FileName, bSaving );
	std::error_code   ec;
	if( m_FileName[0] != '\0' && std::filesystem::exists( path, ec ) )
	{
		ImGui::TextColored( kColorAccentBright, "%s is already there, %s replaces it", std::filesystem::path( path ).filename().string().c_str(), bSaving ? "saving" : "exporting" );
	}

	if( !bSaving )
	{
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
