#include "modelEditor.h"

#include "components/previewModelComponent.h"
#include "modelOperations.h"

#include <components/cameraComponent.h>
#include <components/lightComponent.h>
#include <components/modelComponent.h>
#include <core/app.h>
#include <editor/debugDraw.h>
#include <editor/editorStyle.h>
#include <editor/inspector.h>
#include <gfx/color.h>
#include <gfx/material.h>
#include <gfx/model.h>
#include <gfx/model/objFile.h>
#include <gfx/shader.h>
#include <gfx/texture.h>
#include <math/mathHelpers.h>
#include <math/matrix.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>

#include <imgui.h>
#include <imgui_internal.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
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
constexpr const char* kImportPopup      = "Import Model";
constexpr const char* kSaveAsPopup      = "Save Model As";
constexpr const char* kRenamePopup      = "Rename Mesh";
constexpr const char* kAssetWindow       = "Asset";
constexpr const char* kTimelineWindow    = "Timeline";

// Note: The engine's plane, which faces up, stretched under the model
constexpr const char* kGroundModel = "plane";

// Note: The engine's bone shape, drawn between joints to show skeletons
constexpr const char* kBoneModel = "bone";

// Note: The sun comes from high up and to one side, so shapes read well
const Vec3 kSunDirection = Vec3( -0.4f, -0.8f, -0.6f ).Normalized();

// Note: The model's index range of a mesh, or of one sub-mesh when subMeshIndex is not -1
AABB GetSelectionBoundingVolume( const ModelData& data, int meshIndex, int subMeshIndex )
{
	if( meshIndex < 0 )
		return AABB();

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

bool IsSameRotation( const Quat& a, const Quat& b )
{
	return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
}

bool IsIdentity( const Transform& transform )
{
	return transform.position == Vec3::V_Zero && IsSameRotation( transform.rotation, Quat() ) && transform.scale == Vec3::V_One;
}

// Note: The materials a sub-mesh can use: none, the model's own, then every material of its libraries, each name once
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

// Note: Explains the last item when the mouse rests on it, greyed out items included
void ShowTooltip( const char* text )
{
	ImGui::SetItemTooltip( "%s", text );
}

// Note: Greyed text that wraps at the panel's edge, for what a section works on
void ShowWrappedNote( const char* text )
{
	ImGui::PushTextWrapPos( 0.0f );
	ImGui::TextDisabled( "%s", text );
	ImGui::PopTextWrapPos();
}

// Note: A full-width button, so the tools line up in a column, with what it does on hover
bool ToolButton( const char* label, const char* tooltip )
{
	const bool bPressed = ImGui::Button( label, ImVec2( -1.0f, 0.0f ) );
	ShowTooltip( tooltip );
	return bPressed;
}

// Note: The properties the Curves panel shows, as animation names them and as it labels them
const char* const kCurveProperties[3]     = { "Lcl Translation", "Lcl Rotation", "Lcl Scaling" };
const char* const kCurvePropertyLabels[3] = { "Translation", "Rotation", "Scale" };
const char* const kAxisLabels[3]          = { "X", "Y", "Z" };

int GetCurvePropertyIndex( const std::string& property )
{
	for( int i = 0; i < 3; ++i )
	{
		if( property == kCurveProperties[i] )
			return i;
	}
	return -1;
}

// Note: X red, Y green and Z blue, as Blender draws them, dimmer for curves that aren't selected
ImU32 GetAxisColour( int axis, bool bSelected )
{
	const int alpha = bSelected ? 255 : 150;
	return axis == 0 ? IM_COL32( 235, 85, 85, alpha ) : ( axis == 1 ? IM_COL32( 110, 205, 95, alpha ) : IM_COL32( 90, 140, 245, alpha ) );
}

AnimationCurve* FindCurve( AnimationClip& clip, const CurveRef& ref )
{
	if( ref.layer < 0 || ref.layer >= static_cast<int>( clip.layers.size() ) )
		return nullptr;

	std::vector<AnimationChannel>& channels = clip.layers[ref.layer].channels;
	if( ref.channel < 0 || ref.channel >= static_cast<int>( channels.size() ) || ref.axis < 0 || ref.axis > 2 || !channels[ref.channel].curves[ref.axis].has_value() )
		return nullptr;

	return &*channels[ref.channel].curves[ref.axis];
}

const AnimationCurve* FindCurve( const AnimationClip& clip, const CurveRef& ref )
{
	return FindCurve( const_cast<AnimationClip&>( clip ), ref );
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
	const shared<Model> model = App::GetSession().GetResourceManager().FindResource<Model>( modelName );
	if( model == nullptr )
	{
		GAIA_ERROR( "Model Editor: there is no model called {} in the project", modelName );
		return false;
	}

	return ImportModel( model->GetPath() );
}

bool ModelEditor::ImportModel( std::string_view path )
{
	if( !m_Model.Import( path ) )
		return false;

	m_SelectedNode    = -1;
	m_SelectedSubMesh = -1;
	ClearElementSelection();
	SetPendingTransform( Transform() );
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
	m_SelectedNode    = -1;
	m_SelectedSubMesh = -1;
	ClearElementSelection();
	SetPendingTransform( Transform() );
	ShowModel();
}

void ModelEditor::FrameModel()
{
	Entity*    camera         = FindPreviewEntity( m_CameraId );
	const AABB boundingVolume = GetShownBoundingVolume();
	if( camera == nullptr || boundingVolume.IsEmpty() )
		return;

	if( OrbitCameraComponent* orbit = camera->GetComponent<OrbitCameraComponent>() )
	{
		orbit->Frame( boundingVolume );
		m_OrbitDistance = orbit->GetDistance();
	}

	// Note: The free camera keeps looking the way it does and steps back until the whole model fits, as the orbit does
	if( FreeCameraComponent* free = camera->GetComponent<FreeCameraComponent>() )
	{
		m_OrbitDistance = OrbitCameraComponent::GetFramingDistance( boundingVolume, free->GetHorizontalFOV() );
		camera->SetPosition( boundingVolume.GetCenter() - camera->GetRotation().Rotate( Vec3::V_Front ) * Scalar( m_OrbitDistance ) );
		FitFreeCamera( *free );
	}
}

void ModelEditor::FitFreeCamera( FreeCameraComponent& free ) const
{
	// Note: The planes follow the orbit's distance, as the orbit's own do, so a model of any size stays in view. The speed
	// stays the editor's, a model in centimetres is resized to metres in the Asset tab instead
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
		// Note: The free camera reads its angles from the entity, which the orbit left looking the way it does. Its
		// planes follow the orbit's distance, as the orbit's own do, so a model of any size stays in view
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
		// Note: The orbit takes over where the free camera is, turning around the point the orbit's last distance ahead
		const FreeCameraComponent* free      = camera->GetComponent<FreeCameraComponent>();
		const float                fov       = free != nullptr ? free->GetHorizontalFOV() : 70.0f;
		const Vec3                 position  = camera->GetPosition();
		const Vec3                 direction = camera->GetRotation().Rotate( Vec3::V_Front );
		camera->RemoveComponent<FreeCameraComponent>();

		shared<OrbitCameraComponent> orbit = camera->AddComponent<OrbitCameraComponent>();
		orbit->SetHorizontalFOV( fov );
		orbit->LookFrom( position, direction, m_OrbitDistance );
	}

	m_CameraMode = mode;
}

bool ModelEditor::ApplyEdit( std::string_view label, const std::function<bool( ModelAsset& )>& edit )
{
	if( !m_Model.Apply( label, edit ) )
		return false;

	ClampSelection();
	ShowModel();
	return true;
}

bool ModelEditor::ApplyGeometryEdit( std::string_view label, int nodeIndex, const std::function<bool( PolygonMesh& )>& edit )
{
	if( m_Model.GetNodeGeometry( nodeIndex ) == nullptr )
		return false;

	return ApplyEdit( label, [nodeIndex, &edit]( ModelAsset& asset ) { return edit( asset.geometries[asset.nodes[nodeIndex].geometry] ); } );
}

const PolygonMesh* ModelEditor::GetSelectedGeometry() const
{
	return m_Model.GetNodeGeometry( m_SelectedNode );
}

Matrix44 ModelEditor::GetSelectedNodeMatrix() const
{
	const Matrix44 pending = GetPendingTransform().ToMatrix44();
	return m_SelectedNode >= 0 ? pending * m_Model.GetAsset().GetGeometryMatrix( static_cast<u32>( m_SelectedNode ) ) : pending;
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
	const Transform pending = GetPendingTransform();
	if( IsIdentity( pending ) )
		return false;

	const Matrix44 matrix = pending.ToMatrix44();
	SetPendingTransform( Transform() );
	return ApplyEdit( "Apply Transform", [&matrix]( ModelAsset& asset ) {
		ModelOperations::Transform( asset, matrix );
		return true;
	} );
}

std::vector<u32> ModelEditor::GetSelectedPositions() const
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	if( geometry == nullptr )
		return {};

	if( m_SelectedVertex != PolygonCorner::kNoIndex )
		return { m_SelectedVertex };

	if( m_bEdgeSelected )
		return { m_SelectedEdge.a, m_SelectedEdge.b };

	if( m_SelectedFace != PolygonCorner::kNoIndex )
		return ModelSelection::GetPolygonPositions( *geometry, m_SelectedFace );

	return ModelSelection::GetMeshPositions( *geometry, m_SelectedSubMesh );
}

bool ModelEditor::GetGizmoTarget( Transform& outTransform ) const
{
	if( m_Model.IsEmpty() )
		return false;

	if( m_Model.IsLiveEditing() )
	{
		outTransform = m_SelectionDrag.current;
		return true;
	}

	// Note: A bone or group sits where it is shown, turned with it. While a clip is shown it moves only to set keys
	if( m_SelectedNode >= 0 && GetSelectedGeometry() == nullptr )
	{
		if( GetShownClip() != nullptr && !m_bAutoKey )
			return false;

		const Matrix44 world = GetPendingTransform().ToMatrix44() * GetPosedModelMatrix( static_cast<u32>( m_SelectedNode ) );
		outTransform         = Transform( Vec3( world.col[3] ), Transform::FromMatrix44( world ).rotation, Vec3::V_One );
		return true;
	}

	// Note: The selection's centre in the world, or the whole model's pending transform when nothing is selected
	const std::vector<u32> positions = GetSelectedPositions();
	if( positions.empty() )
	{
		outTransform = GetPendingTransform();
		return true;
	}

	const Vec3 centre = Vec3( GetSelectedNodeMatrix() * Vec4( ModelSelection::GetCentre( *GetSelectedGeometry(), positions ), 1.0f ) );
	outTransform      = Transform( centre, Quat(), Vec3::V_One );
	return true;
}

void ModelEditor::SetGizmoTarget( const Transform& transform )
{
	// Note: A bone or group moves as the gizmo does, from where both were when the drag started
	if( m_SelectedNode >= 0 && GetSelectedGeometry() == nullptr )
	{
		if( !m_Model.IsLiveEditing() )
		{
			GetGizmoTarget( m_SelectionDrag.start );
			m_SelectionDrag.startNodeMatrix = GetPosedModelMatrix( static_cast<u32>( m_SelectedNode ) );
		}

		const Transform& start   = m_SelectionDrag.start;
		const char*      verb    = !IsSameRotation( transform.rotation, start.rotation ) ? "Rotate" : !( transform.scale == start.scale ) ? "Scale" : "Move";
		const Matrix44   pending = GetPendingTransform().ToMatrix44();
		const Matrix44   world   = transform.ToMatrix44() * start.ToMatrix44().Inverse() * pending * m_SelectionDrag.startNodeMatrix;
		MoveSelectedNode( pending.Inverse() * world, verb );
		m_SelectionDrag.current = transform;
		return;
	}

	if( !m_Model.IsLiveEditing() )
	{
		const std::vector<u32> positions = GetSelectedPositions();
		if( positions.empty() )
		{
			SetPendingTransform( transform );
			return;
		}

		// Note: The drag starts from where the gizmo was, and every frame moves the vertices from where they started
		const PolygonMesh& mesh = *GetSelectedGeometry();
		GetGizmoTarget( m_SelectionDrag.start );
		m_SelectionDrag.positions = positions;
		m_SelectionDrag.polygons  = ModelSelection::GetPolygonsAtPositions( mesh, positions );
		m_SelectionDrag.startPositions.clear();
		for( const u32 position : positions )
		{
			m_SelectionDrag.startPositions.push_back( mesh.positions[position] );
		}

		// Note: Named after what the first change did, the gizmo or a Transform field, like "Rotate Face"
		const Transform& start = m_SelectionDrag.start;
		const char*      verb  = !IsSameRotation( transform.rotation, start.rotation ) ? "Rotate" : !( transform.scale == start.scale ) ? "Scale" : "Move";
		m_Model.BeginLiveEdit( std::string( verb ) + " " + ModelSelection::GetModeName( m_SelectionMode ) );
	}

	m_SelectionDrag.current = transform;

	// Note: The move happens in the selected node's own space, where its geometry is
	const Matrix44 move      = ModelSelection::GetLocalMove( m_SelectionDrag.start.ToMatrix44(), transform.ToMatrix44(), GetSelectedNodeMatrix() );
	const float    angle     = m_AutoSmoothAngle;
	const int      nodeIndex = m_SelectedNode;
	m_Model.UpdateLiveEdit( [this, &move, angle, nodeIndex]( ModelAsset& asset ) {
		PolygonMesh& mesh = asset.geometries[asset.nodes[nodeIndex].geometry];
		for( u64 i = 0; i < m_SelectionDrag.positions.size(); ++i )
		{
			mesh.positions[m_SelectionDrag.positions[i]] = Vec3( move * Vec4( m_SelectionDrag.startPositions[i], 1.0f ) );
		}

		// Note: The faces around the moved vertices are smoothed again, like Blender's Auto Smooth
		ModelOperations::AutoSmooth( mesh, angle, m_SelectionDrag.polygons );
	} );
}

void ModelEditor::MoveSelectedNode( const Matrix44& modelMatrix, const char* verb )
{
	const int  nodeIndex = m_SelectedNode;
	const bool bKey      = GetShownClip() != nullptr;
	if( !m_Model.IsLiveEditing() )
	{
		const bool bBone = m_Model.GetAsset().nodes[nodeIndex].IsBone();
		m_Model.BeginLiveEdit( std::string( verb ) + ( bBone ? " Bone" : " Node" ) + ( bKey ? ", Auto Key" : "" ) );
	}

	// Note: Where the gizmo follows it, as GetGizmoTarget places it
	const Matrix44 world    = GetPendingTransform().ToMatrix44() * modelMatrix;
	m_SelectionDrag.current = Transform( Vec3( world.col[3] ), Transform::FromMatrix44( world ).rotation, Vec3::V_One );

	if( !bKey )
	{
		m_Model.UpdateLiveEdit( [nodeIndex, &modelMatrix]( ModelAsset& asset ) { ModelOperations::SetNodeModelMatrix( asset, nodeIndex, modelMatrix ); } );
		return;
	}

	// Note: Keyed on the frame the time is on, inside its parent as it is posed there
	m_bAnimationPlays = false;
	m_AnimationTime   = static_cast<double>( GetCurrentFrame() ) / m_Model.GetAsset().frameRate;
	const ModelAsset& asset     = m_Model.GetAsset();
	const u32         parent    = asset.nodes[nodeIndex].parent;
	const Matrix44    parentPose = parent < asset.nodes.size() ? GetPosedModelMatrix( parent ) : asset.fileToModel;
	const ::Transform local     = Transform::FromMatrix44( parentPose.Inverse() * modelMatrix );
	const u64         clipIndex = static_cast<u64>( m_AnimationClip );
	const i64         time      = GetCurrentKeyTime();
	m_Model.UpdateLiveEdit( [clipIndex, nodeIndex, time, &local]( ModelAsset& edited ) { ModelOperations::KeyNodeTransform( edited, clipIndex, nodeIndex, time, local ); } );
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
	sun->SetRotation( LookAtQuat( kSunDirection, Vec3::V_Up ) );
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
	// Note: Without a model, a unit box at the origin, so the scene still shows a ground
	AABB placed = GetShownBoundingVolume();
	if( placed.IsEmpty() )
	{
		placed.Add( Vec3( -0.5f, 0.0f, -0.5f ) );
		placed.Add( Vec3( 0.5f, 1.0f, 0.5f ) );
	}

	const Vec3  center = placed.GetCenter();
	const float radius = Max( placed.GetRadius(), 0.01f );

	// Note: The shadow box starts at the sun and covers the model's sphere and the ground around it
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
			groundModel->SetModel( m_bShowGround ? kGroundModel : "" );
		}
	}
}

Entity* ModelEditor::FindPreviewEntity( u64 id ) const
{
	Level* level = App::GetSession().GetCurrentLevel();
	return level != nullptr ? level->FindEntity( id ) : nullptr;
}

Transform ModelEditor::GetPendingTransform() const
{
	const Entity* modelEntity = FindPreviewEntity( m_ModelId );
	return modelEntity != nullptr ? modelEntity->GetTransform() : Transform();
}

void ModelEditor::SetPendingTransform( const Transform& transform )
{
	if( Entity* modelEntity = FindPreviewEntity( m_ModelId ) )
	{
		modelEntity->SetTransform( transform );
	}

	PlaceSunAndGround();
}

AABB ModelEditor::GetShownBoundingVolume() const
{
	const AABB boundingVolume = m_Model.GetDrawData().GetBoundingVolume();
	if( boundingVolume.IsEmpty() )
		return boundingVolume;

	// Note: The bounding volume around the transformed corners, which holds the transformed model
	const Matrix44 matrix = GetPendingTransform().ToMatrix44();
	Vec3           corners[8];
	boundingVolume.GetCorners( corners );

	AABB shown;
	for( const Vec3& corner : corners )
	{
		shown.Add( Vec3( matrix * Vec4( corner, 1.0f ) ) );
	}
	return shown;
}

void ModelEditor::ClampSelection()
{
	const std::vector<MeshData>& meshes = m_Model.GetDrawData().meshes;
	if( m_SelectedNode >= static_cast<int>( meshes.size() ) )
	{
		m_SelectedNode    = -1;
		m_SelectedSubMesh = -1;
		return;
	}

	if( m_SelectedNode >= 0 && m_SelectedSubMesh >= static_cast<int>( meshes[m_SelectedNode].subMeshes.size() ) )
	{
		m_SelectedSubMesh = -1;
	}

	// Note: Edits that keep the vertices and faces where they are, like moving them, keep the selection
	const PolygonMesh* geometry = GetSelectedGeometry();
	if( geometry == nullptr )
	{
		ClearElementSelection();
		return;
	}

	const PolygonMesh& mesh = *geometry;
	if( m_SelectedVertex != PolygonCorner::kNoIndex && m_SelectedVertex >= mesh.positions.size() )
	{
		m_SelectedVertex = PolygonCorner::kNoIndex;
	}
	if( m_SelectedFace != PolygonCorner::kNoIndex && m_SelectedFace >= mesh.polygons.size() )
	{
		m_SelectedFace = PolygonCorner::kNoIndex;
	}
	if( m_bEdgeSelected && m_SelectedEdge.b >= mesh.positions.size() )
	{
		m_bEdgeSelected = false;
	}
}

void ModelEditor::ClearElementSelection()
{
	m_SelectedVertex = PolygonCorner::kNoIndex;
	m_SelectedFace   = PolygonCorner::kNoIndex;
	m_bEdgeSelected  = false;
}

bool ModelEditor::HasElementSelection() const
{
	return m_SelectedVertex != PolygonCorner::kNoIndex || m_SelectedFace != PolygonCorner::kNoIndex || m_bEdgeSelected;
}

void ModelEditor::SetSelectionMode( SelectionMode mode )
{
	m_SelectionMode = mode;
	ClearElementSelection();
}

ScreenProjection ModelEditor::GetScreenProjection() const
{
	ScreenProjection    projection;
	const RenderCamera* camera = App::GetRenderer().GetCamera();
	projection.size            = App::GetRenderer().GetRenderTarget().GetSize();
	if( camera != nullptr )
	{
		projection.modelViewProjection = camera->GetProjectionMatrix( projection.size ) * camera->GetViewMatrix() * GetSelectedNodeMatrix();
	}
	return projection;
}

void ModelEditor::OnViewportPicked( const PickResult& result, Vec2 pixel )
{
	ClearElementSelection();

	// Note: Only the model counts, a click on the ground or the sky clears the selection
	const Entity*                modelEntity = FindPreviewEntity( m_ModelId );
	const PreviewModelComponent* preview     = modelEntity != nullptr ? modelEntity->GetComponent<PreviewModelComponent>() : nullptr;
	const ModelAssetLookups&     lookups     = m_Model.GetLookups();
	if( preview == nullptr || result.renderable != static_cast<const Renderable*>( preview ) || result.triangle >= lookups.triangleToPolygon.size() )
	{
		m_SelectedNode    = -1;
		m_SelectedSubMesh = -1;
		return;
	}

	// Note: The node is selected first, the vertex and edge are found in its own space
	m_SelectedNode             = static_cast<int>( lookups.triangleToNode[result.triangle] );
	const PolygonMesh& mesh    = *GetSelectedGeometry();
	const u32          polygon = lookups.triangleToPolygon[result.triangle];
	m_SelectedSubMesh          = m_SelectionMode == SelectionMode::Mesh ? -1 : static_cast<int>( ModelSelection::GetSubMeshIndex( mesh, polygon ) );
	m_MeshNameIndex            = -1;
	m_bRevealSelection         = true;

	switch( m_SelectionMode )
	{
	case SelectionMode::Vertex:
		m_SelectedVertex = ModelSelection::FindNearestVertex( mesh, polygon, GetScreenProjection(), pixel );
		break;
	case SelectionMode::Edge:
		m_bEdgeSelected = ModelSelection::FindNearestEdge( mesh, polygon, GetScreenProjection(), pixel, m_SelectedEdge );
		break;
	case SelectionMode::Face:
		m_SelectedFace = polygon;
		break;
	default:
		break;
	}
}

void ModelEditor::DrawMenus()
{
	if( ImGui::BeginMenu( "File" ) )
	{
		if( ImGui::MenuItem( "New" ) )
		{
			NewModel();
		}

		const std::vector<std::string> modelNames = App::GetSession().GetResourceManager().GetResourceNames<Model>();
		if( ImGui::BeginMenu( "Open", !modelNames.empty() ) )
		{
			for( const std::string& modelName : modelNames )
			{
				if( ImGui::MenuItem( modelName.c_str() ) )
				{
					OpenModel( modelName );
				}
			}

			ImGui::EndMenu();
		}

		if( ImGui::MenuItem( "Import..." ) )
		{
			m_bImportRequested = true;
		}

		ImGui::Separator();

		// Note: Save writes back to the file the model came from, Save As to any .obj path
		if( ImGui::MenuItem( "Save", "Ctrl+S", false, !m_Model.IsEmpty() && !m_Model.GetSourcePath().empty() ) )
		{
			m_Model.Save();
		}
		ShowTooltip( "Writes the model back to the file it came from, .obj or .fbx. An OBJ's materials stay in their .mtl files, an FBX keeps everything the editor doesn't change" );

		if( ImGui::MenuItem( "Save As...", nullptr, false, !m_Model.IsEmpty() ) )
		{
			m_bSaveAsRequested = true;
		}

		ImGui::EndMenu();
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

		if( ImGui::MenuItem( "Bounding Volume", nullptr, m_bShowBoundingVolume ) )
		{
			m_bShowBoundingVolume = !m_bShowBoundingVolume;
		}

		if( ImGui::MenuItem( "Debug Draw Mesh", nullptr, m_bDebugDrawMesh ) )
		{
			m_bDebugDrawMesh = !m_bDebugDrawMesh;
		}
		ShowTooltip( "Draws the selected mesh's faces and edges see-through in a light colour, over the model, so its shape shows from any side. The selection stays blue on top" );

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

}

bool ModelEditor::DrawViewportOverlay( Vec2 position, Vec2 size )
{
	// Note: Dropdowns in the Viewport's top left corner, like Unity's and Blender's, on a see-through background so the
	// model shows around them
	const float margin = 8.0f * GetDisplayScale();
	ImGui::SetCursorScreenPos( ImVec2( position.x + margin, position.y + margin ) );

	ImGui::PushStyleColor( ImGuiCol_FrameBg, RGBColor( 0x232323, 0.85f ) );
	ImGui::PushStyleColor( ImGuiCol_FrameBgHovered, RGBColor( 0x3A3A3A, 0.9f ) );
	ImGui::PushStyleColor( ImGuiCol_Button, RGBColor( 0x232323, 0.85f ) );
	ImGui::PushStyleColor( ImGuiCol_ButtonHovered, RGBColor( 0x3A3A3A, 0.9f ) );
	ImGui::PushStyleVar( ImGuiStyleVar_FramePadding, ImVec2( 8.0f * GetDisplayScale(), 5.0f * GetDisplayScale() ) );
	ImGui::PushStyleVar( ImGuiStyleVar_FrameRounding, 4.0f * GetDisplayScale() );

	bool bOver = GetGizmo().DrawDropdown();
	ShowTooltip( "What the gizmo does and which axes it follows" );

	ImGui::SameLine( 0.0f, margin );
	const std::string preview = std::string( "Select: " ) + ModelSelection::GetModeName( m_SelectionMode );
	const bool        bOpen   = ImGui::BeginCombo( "##Select", preview.c_str(), ImGuiComboFlags_WidthFitPreview );
	bOver |= ImGui::IsItemHovered();
	ShowTooltip( "What a click in the Viewport selects, also on the keys 1 to 5" );
	if( bOpen )
	{
		for( int i = 0; i < kSelectionModeCount; ++i )
		{
			const SelectionMode mode     = static_cast<SelectionMode>( i );
			const std::string   shortcut = std::to_string( i + 1 );
			if( ImGui::MenuItem( ModelSelection::GetModeName( mode ), shortcut.c_str(), m_SelectionMode == mode ) )
			{
				SetSelectionMode( mode );
			}
		}
		ImGui::EndCombo();
	}

	// Note: Switching keeps the view, so flying in to look closer and orbiting again starts from there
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

	ImGui::PopStyleVar( 2 );
	ImGui::PopStyleColor( 4 );
	return bOver;
}

void ModelEditor::DrawPanels()
{
	UpdateAnimation();
	DrawModelPanel();
	DrawInspector();
	DrawAssetPanel();
	DrawStatistics();
	DrawTimeline();
	DrawImportPopup();
	DrawSaveAsPopup();
	DrawRenamePopup();
	DrawMaterialEditor();
	DrawNewMaterialPopup();
	DrawDebugShapes();

	// Note: A drag of the selection becomes one undo step once the gizmo, or a Transform field, is let go
	if( m_Model.IsLiveEditing() && !GetGizmo().IsInUse() && !ImGui::IsAnyItemActive() )
	{
		m_Model.EndLiveEdit();
	}

	// Note: Shortcuts only while no text field is being typed in
	if( ImGui::GetIO().WantTextInput )
		return;

	// Note: F2 renames the selected mesh, like in Blender and most file browsers
	if( ImGui::IsKeyChordPressed( ImGuiKey_F2 ) && m_SelectedNode >= 0 && !HasElementSelection() )
	{
		RequestRename( m_SelectedNode );
	}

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
		// Note: A model without a file yet asks where to save it
		if( m_Model.GetSourcePath().empty() )
		{
			m_bSaveAsRequested = true;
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

	// Note: The number keys pick the selection mode, like Blender's 1, 2 and 3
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

	// Note: The Timeline runs along the bottom, under both the Viewport and the Inspector
	ImGuiID timelineNode = 0;
	ImGuiID topNode      = 0;
	ImGui::DockBuilderSplitNode( remainingNode, ImGuiDir_Down, 0.28f, &timelineNode, &topNode );
	ImGui::DockBuilderDockWindow( kTimelineWindow, timelineNode );

	ImGuiID inspectorNode = 0;
	ImGuiID middleNode    = 0;
	ImGui::DockBuilderSplitNode( topNode, ImGuiDir_Right, 0.25f, &inspectorNode, &middleNode );

	// Note: Statistics sits just under the Viewport, tall enough for its tab and one line of text
	const ImGuiStyle&   style           = ImGui::GetStyle();
	const float         statisticsHeight = ImGui::GetFrameHeight() * 2.0f + style.WindowPadding.y * 2.0f + style.ItemSpacing.y;
	const ImGuiDockNode* middle          = ImGui::DockBuilderGetNode( middleNode );
	const float          statisticsShare = middle != nullptr && middle->Size.y > 0.0f ? Clamp( statisticsHeight / middle->Size.y, 0.02f, 0.5f ) : 0.08f;
	ImGuiID              statisticsNode  = 0;
	ImGuiID              centerNode      = 0;
	ImGui::DockBuilderSplitNode( middleNode, ImGuiDir_Down, statisticsShare, &statisticsNode, &centerNode );

	ImGui::DockBuilderDockWindow( kModelWindow, modelNode );
	// Note: The Asset tab shares the Inspector's place
	ImGui::DockBuilderDockWindow( kAssetWindow, inspectorNode );
	ImGui::DockBuilderDockWindow( kInspectorWindow, inspectorNode );
	ImGui::DockBuilderDockWindow( kStatisticsWindow, statisticsNode );
	viewportNode = centerNode;
}

void ModelEditor::DrawDebugShapes()
{
	const ModelData& data   = m_Model.GetDrawData();
	const Matrix44   matrix = GetPendingTransform().ToMatrix44();

	// Note: Outlines show through the model, normals hide behind its surfaces
	if( m_bShowBoundingVolume )
	{
		debugDraw::DrawBox( data.GetBoundingVolume(), matrix, ToColor( kColorTextDisabled ), false );
	}

	// Note: The weight view follows the bone last selected
	const ModelAsset& asset = m_Model.GetAsset();
	if( m_SelectedNode >= 0 && asset.nodes[m_SelectedNode].IsBone() )
	{
		m_WeightBone = m_SelectedNode;
	}
	if( m_bShowWeights )
	{
		DrawWeights( matrix );
	}

	if( m_bDrawSkeleton )
	{
		DrawSkeleton( matrix );
	}

	// Note: Before the selection, so the selection is drawn on top of it
	if( m_bDebugDrawMesh && GetSelectedGeometry() != nullptr )
	{
		DrawMeshDebug( GetSelectedNodeMatrix() );
	}

	// Note: A vertex, edge or face is highlighted alone, the box of the mesh it is in would only hide it
	if( HasElementSelection() )
	{
		DrawElementHighlight( GetSelectedNodeMatrix() );
	}
	else
	{
		debugDraw::DrawBox( GetSelectionBoundingVolume( data, m_SelectedNode, m_SelectedSubMesh ), matrix, ToColor( kColorAccentBright ), false );
	}

	if( m_bShowNormals )
	{
		DrawNormals( matrix );
	}
}

void ModelEditor::DrawBoneShape( const Vec3& from, const Vec3& to, bool bSelected )
{
	// Note: The engine's bone model, read once. A plain line without it
	if( !m_bBoneShapeLoaded )
	{
		m_bBoneShapeLoaded = true;
		ModelAsset          shape;
		const shared<Model> model = App::GetSession().GetResourceManager().FindResource<Model>( kBoneModel );
		if( model != nullptr && ObjFile::Import( model->GetPath(), shape ) && !shape.geometries.empty() )
		{
			m_BoneShape      = shape.geometries[0];
			m_BoneShapeEdges = m_BoneShape.GetEdges();
		}
	}

	const Color edge = bSelected ? ToColor( kColorAccentBright ) : Color::FromHexRGB( 0xD8D8D8 );
	const Color fill = edge.WithAlpha( bSelected ? 0.45f : 0.25f );
	const Vec3  along = to - from;
	const float length = sqrtf( along.LengthSq() );
	if( length < 1e-6f )
		return;
	if( m_BoneShape.positions.empty() )
	{
		debugDraw::DrawLine( from, to, edge, false );
		return;
	}

	// Note: The shape's Y runs from joint to joint, X and Z around it, all scaled by the bone's length
	const Vec3 y      = along * Scalar( 1.0f / length );
	const Vec3 helper = fabsf( y.y ) < 0.99f ? Vec3::V_Up : Vec3( 1.0f, 0.0f, 0.0f );
	const Vec3 x      = Cross( helper, y ).Normalized();
	const Vec3 z      = Cross( x, y );
	const Matrix44 matrix( Vec4( x * Scalar( length ), 0.0f ), Vec4( y * Scalar( length ), 0.0f ), Vec4( z * Scalar( length ), 0.0f ), Vec4( from, 1.0f ) );
	auto toWorld = [&]( u32 position ) { return Vec3( matrix * Vec4( m_BoneShape.positions[position], 1.0f ) ); };

	for( const Polygon& polygon : m_BoneShape.polygons )
	{
		const Vec3 first = toWorld( m_BoneShape.corners[polygon.firstCorner].position );
		for( u32 i = 1; i + 1 < polygon.cornerCount; ++i )
		{
			debugDraw::DrawTriangle( first, toWorld( m_BoneShape.corners[polygon.firstCorner + i].position ), toWorld( m_BoneShape.corners[polygon.firstCorner + i + 1].position ), fill, false );
		}
	}
	for( const PolygonEdge& shapeEdge : m_BoneShapeEdges )
	{
		debugDraw::DrawLine( toWorld( shapeEdge.a ), toWorld( shapeEdge.b ), edge, false );
	}
}

void ModelEditor::DrawSkeleton( const Matrix44& transform )
{
	// Note: Each bone is drawn from its joint to each child bone's, over the model so the whole skeleton shows. A bone
	// with no child bone points on along its parent's bone for half its length, so it can still be seen and picked
	const ModelAsset& asset = m_Model.GetAsset();
	auto              joint = [&]( u32 node ) { return Vec3( transform * GetPosedModelMatrix( node ) * Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) ); };
	for( u32 node = 0; node < asset.nodes.size(); ++node )
	{
		if( !asset.nodes[node].IsBone() )
			continue;

		bool bHasChildBone = false;
		for( u32 child = 0; child < asset.nodes.size(); ++child )
		{
			if( asset.nodes[child].parent == node && asset.nodes[child].IsBone() )
			{
				DrawBoneShape( joint( node ), joint( child ), static_cast<int>( node ) == m_SelectedNode );
				bHasChildBone = true;
			}
		}

		const u32 parent = asset.nodes[node].parent;
		if( !bHasChildBone && parent < asset.nodes.size() && asset.nodes[parent].IsBone() )
		{
			const Vec3 position = joint( node );
			DrawBoneShape( position, position + ( position - joint( parent ) ) * Scalar( 0.5f ), static_cast<int>( node ) == m_SelectedNode );
		}
	}
}

void ModelEditor::DrawMeshDebug( const Matrix44& transform )
{
	const PolygonMesh& mesh = *GetSelectedGeometry();

	// Note: A paler shade of the selection's blue, so the selection still stands out on top of it
	const Color light = Color::FromHexRGB( 0xA6D2F5 );
	const Color edge  = light.WithAlpha( 0.7f );
	const Color fill  = light.WithAlpha( 0.15f );
	auto toWorld = [&]( u32 position ) { return Vec3( transform * Vec4( mesh.positions[position], 1.0f ) ); };

	// Note: Over the model and see-through, so faces behind show as well. A side two faces share is drawn once, or it
	// would look brighter than the mesh's open edges
	std::unordered_set<u64> drawnSides;
	for( const Polygon& polygon : mesh.polygons )
	{
		const Vec3 first = toWorld( mesh.corners[polygon.firstCorner].position );
		for( u32 i = 0; i < polygon.cornerCount; ++i )
		{
			const u32  from = mesh.corners[polygon.firstCorner + i].position;
			const u32  to   = mesh.corners[polygon.firstCorner + ( i + 1 ) % polygon.cornerCount].position;
			const Vec3 a    = toWorld( from );
			const Vec3 b    = toWorld( to );
			if( drawnSides.insert( ( static_cast<u64>( Min( from, to ) ) << 32 ) | Max( from, to ) ).second )
			{
				debugDraw::DrawLine( a, b, edge, false );
			}
			if( i >= 1 && i + 1 < polygon.cornerCount )
			{
				debugDraw::DrawTriangle( first, a, b, fill, false );
			}
		}
	}
}

void ModelEditor::DrawElementHighlight( const Matrix44& transform )
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	if( geometry == nullptr )
		return;

	const PolygonMesh& mesh    = *geometry;
	const Color        outline = ToColor( kColorAccentBright );
	auto               toWorld = [&]( u32 position ) { return Vec3( transform * Vec4( mesh.positions[position], 1.0f ) ); };

	// Note: Drawn over the model, so the selection shows from any side
	if( m_SelectedFace != PolygonCorner::kNoIndex )
	{
		const Polygon& polygon = mesh.polygons[m_SelectedFace];
		const Color    fill    = outline.WithAlpha( 0.35f );
		const Vec3     first   = toWorld( mesh.corners[polygon.firstCorner].position );
		for( u32 i = 0; i < polygon.cornerCount; ++i )
		{
			const Vec3 from = toWorld( mesh.corners[polygon.firstCorner + i].position );
			const Vec3 to   = toWorld( mesh.corners[polygon.firstCorner + ( i + 1 ) % polygon.cornerCount].position );
			debugDraw::DrawLine( from, to, outline, false );
			if( i >= 1 && i + 1 < polygon.cornerCount )
			{
				debugDraw::DrawTriangle( first, from, to, fill, false );
			}
		}
	}

	if( m_bEdgeSelected )
	{
		debugDraw::DrawLine( toWorld( m_SelectedEdge.a ), toWorld( m_SelectedEdge.b ), outline, false );
	}

	if( m_SelectedVertex != PolygonCorner::kNoIndex )
	{
		// Note: A small cross along the three axes, its size a share of the distance so it looks the same near or far
		const Vec3    position = toWorld( m_SelectedVertex );
		const Entity* camera   = FindPreviewEntity( m_CameraId );
		const float   distance = camera != nullptr ? sqrtf( ( camera->GetPosition() - position ).LengthSq() ) : 1.0f;
		const Scalar  halfSize( distance * 0.015f );
		for( const Vec3& axis : { Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ) } )
		{
			debugDraw::DrawLine( position - axis * halfSize, position + axis * halfSize, outline, false );
		}
	}
}

void ModelEditor::DrawNormals( const Matrix44& transform )
{
	const ModelData& data = m_Model.GetDrawData();
	if( data.normals.size() != data.positions.size() )
		return;

	// Note: Normals turn with the inverse transpose, so they stay at right angles to the surface under uneven scale. A
	// flattening transform has no inverse, nothing is drawn then
	const Matrix33 linear( Vec3( transform.col[0] ), Vec3( transform.col[1] ), Vec3( transform.col[2] ) );
	if( fabsf( linear.Determinant() ) < 1e-12f )
		return;

	// Note: The selected sub-mesh's index range, the selected mesh's, or all of them
	std::vector<const SubMeshData*> shownSubMeshes;
	for( int meshIndex = 0; meshIndex < static_cast<int>( data.meshes.size() ); ++meshIndex )
	{
		const std::vector<SubMeshData>& subMeshes = data.meshes[meshIndex].subMeshes;
		for( int subMeshIndex = 0; subMeshIndex < static_cast<int>( subMeshes.size() ); ++subMeshIndex )
		{
			const bool bMeshShown    = m_SelectedNode < 0 || m_SelectedNode == meshIndex;
			const bool bSubMeshShown = m_SelectedSubMesh < 0 || m_SelectedSubMesh == subMeshIndex;
			if( bMeshShown && bSubMeshShown )
			{
				shownSubMeshes.push_back( &subMeshes[subMeshIndex] );
			}
		}
	}

	// Note: The vertices those triangles use, each once even when sub-meshes share it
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

	const Matrix33 inverse = linear.Inverse();
	const Matrix33 normalMatrix( inverse.GetRow( 0 ), inverse.GetRow( 1 ), inverse.GetRow( 2 ) );

	// Note: The length is a share of the model's size, so it reads the same on a cup and on a building
	const float length = Max( GetShownBoundingVolume().GetRadius(), 0.001f ) * 2.0f * m_NormalLength;

	for( u64 i = 0; i < data.positions.size(); ++i )
	{
		if( !bVertexShown[i] )
			continue;

		const Vec3 worldPosition = Vec3( transform * Vec4( data.positions[i], 1.0f ) );
		const Vec3 worldNormal   = ( normalMatrix * data.normals[i] ).Normalized();

		// Note: Coloured like the Normals draw mode, each axis as red, green and blue
		const Color color( worldNormal.x * 0.5f + 0.5f, worldNormal.y * 0.5f + 0.5f, worldNormal.z * 0.5f + 0.5f );
		debugDraw::DrawLine( worldPosition, worldPosition + worldNormal * Scalar( length ), color );
	}
}

bool ModelEditor::RenameMesh( int meshIndex, const std::string& name )
{
	if( !ApplyEdit( "Rename Mesh", [meshIndex, name]( ModelAsset& asset ) { return ModelOperations::RenameNode( asset, meshIndex, name ); } ) )
		return false;

	// Note: The Inspector's name field reads the new name
	m_MeshNameIndex = -1;
	return true;
}

bool ModelEditor::DeleteMesh( int meshIndex )
{
	if( !ApplyEdit( "Delete Mesh", [meshIndex]( ModelAsset& asset ) { return ModelOperations::DeleteNode( asset, meshIndex ); } ) )
		return false;

	m_SelectedNode    = -1;
	m_SelectedSubMesh = -1;
	m_MeshNameIndex   = -1;
	ClearElementSelection();
	return true;
}

bool ModelEditor::SetSubMeshMaterial( int meshIndex, int subMeshIndex, const std::string& materialSlot )
{
	if( !ApplyGeometryEdit( "Change Material", meshIndex, [subMeshIndex, materialSlot]( PolygonMesh& mesh ) { return ModelOperations::SetMaterialSlot( mesh, subMeshIndex, materialSlot ); } ) )
		return false;

	// Note: The sub-mesh can join another one using that material, so its mesh stays selected instead
	m_SelectedNode    = meshIndex;
	m_SelectedSubMesh = -1;
	ClearElementSelection();
	return true;
}

bool ModelEditor::SplitSubMesh( int meshIndex, int subMeshIndex )
{
	if( !ApplyEdit( "Split Sub-mesh", [meshIndex, subMeshIndex]( ModelAsset& asset ) { return ModelOperations::SplitSubMesh( asset, meshIndex, subMeshIndex ); } ) )
		return false;

	// Note: The new mesh comes right after the old one
	m_SelectedNode    = meshIndex + 1;
	m_SelectedSubMesh = -1;
	m_MeshNameIndex   = -1;
	ClearElementSelection();
	return true;
}

void ModelEditor::RequestRename( int meshIndex )
{
	const std::vector<MeshData>& meshes = m_Model.GetDrawData().meshes;
	if( meshIndex < 0 || meshIndex >= static_cast<int>( meshes.size() ) )
		return;

	m_RenameMeshIndex = meshIndex;
	std::strncpy( m_RenameName, meshes[meshIndex].name.c_str(), sizeof( m_RenameName ) - 1 );
	m_RenameName[sizeof( m_RenameName ) - 1] = '\0';
	m_bRenameRequested                       = true;
}

bool ModelEditor::DrawMaterialChoices( int meshIndex, int subMeshIndex )
{
	const ModelData&   data    = m_Model.GetDrawData();
	const std::string& current = data.meshes[meshIndex].subMeshes[subMeshIndex].materialSlot;
	for( const std::string& choice : GetMaterialChoices( data ) )
	{
		if( ImGui::MenuItem( GetSlotLabel( choice ), nullptr, choice == current ) && choice != current )
		{
			const std::string chosen = choice;
			return SetSubMeshMaterial( meshIndex, subMeshIndex, chosen );
		}
	}
	return false;
}

bool ModelEditor::DrawMeshContextMenu( int meshIndex )
{
	if( ImGui::MenuItem( "Rename...", "F2" ) )
	{
		RequestRename( meshIndex );
	}

	bool bEdited = false;
	ImGui::Separator();
	if( ImGui::MenuItem( "Delete" ) )
	{
		bEdited = DeleteMesh( meshIndex );
	}
	return bEdited;
}

bool ModelEditor::DrawSubMeshContextMenu( int meshIndex, int subMeshIndex )
{
	bool bEdited = false;
	if( ImGui::BeginMenu( "Material" ) )
	{
		bEdited = DrawMaterialChoices( meshIndex, subMeshIndex );
		ImGui::EndMenu();
	}

	if( ImGui::MenuItem( "Split into its own mesh", nullptr, false, m_Model.GetDrawData().meshes[meshIndex].subMeshes.size() > 1 ) )
	{
		bEdited = SplitSubMesh( meshIndex, subMeshIndex );
	}
	return bEdited;
}

void ModelEditor::DrawNodeRow( int nodeIndex, bool& bEdited, bool bSkeleton )
{
	const ModelAsset&            asset  = m_Model.GetAsset();
	const std::vector<MeshData>& meshes = m_Model.GetDrawData().meshes;
	const MeshData&              mesh   = meshes[nodeIndex];

	// Note: A node opens onto its sub-meshes, then its children of the same section, bones in the skeleton and the rest
	// with the meshes. One with neither is a leaf
	std::vector<int> children;
	for( int child = 0; child < static_cast<int>( asset.nodes.size() ); ++child )
	{
		if( asset.nodes[child].parent == static_cast<u32>( nodeIndex ) && asset.nodes[child].IsBone() == bSkeleton )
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
	if( nodeIndex == m_SelectedNode && m_SelectedSubMesh < 0 )
	{
		nodeFlags |= ImGuiTreeNodeFlags_Selected;
	}

	// Note: Bones and groups have no triangles, a bone says so, a skinned mesh says it is
	const ModelNode&  node      = asset.nodes[nodeIndex];
	const bool        bSkinned  = asset.FindSkin( node.geometry ) != nullptr;
	const std::string details   = node.geometry < asset.geometries.size() ? std::to_string( GetMeshTriangleCount( mesh ) ) + " tris" + ( bSkinned ? ", skinned" : "" ) : ( node.IsBone() ? "bone" : "" );
	const std::string nodeLabel = ( mesh.name.empty() ? std::string( "(unnamed)" ) : mesh.name ) + "  " + details;

	// Note: After a click in the Viewport, the picked node opens to show its sub-mesh and scrolls into view
	const bool bRevealHere = m_bRevealSelection && nodeIndex == m_SelectedNode;
	if( bRevealHere && m_SelectedSubMesh >= 0 )
	{
		ImGui::SetNextItemOpen( true );
	}

	// Note: The selected node's parents open too, so a bone deep in the skeleton shows
	if( m_bRevealSelection && m_SelectedNode >= 0 && nodeIndex != m_SelectedNode )
	{
		u64 steps = 0;
		for( u32 parent = asset.nodes[m_SelectedNode].parent; parent < asset.nodes.size() && steps++ <= asset.nodes.size(); parent = asset.nodes[parent].parent )
		{
			if( parent == static_cast<u32>( nodeIndex ) )
			{
				ImGui::SetNextItemOpen( true );
				break;
			}
		}
	}

	const bool bOpen = ImGui::TreeNodeEx( reinterpret_cast<void*>( static_cast<intptr_t>( nodeIndex ) ), nodeFlags, "%s", nodeLabel.c_str() );
	if( bRevealHere )
	{
		ImGui::SetScrollHereY();
		m_bRevealSelection = false;
	}
	if( ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen() )
	{
		m_SelectedNode    = nodeIndex;
		m_SelectedSubMesh = -1;
		ClearElementSelection();
	}

	// Note: Right clicking a row selects it and opens what can be done with it
	if( ImGui::BeginPopupContextItem() )
	{
		if( ImGui::IsWindowAppearing() )
		{
			m_SelectedNode    = nodeIndex;
			m_SelectedSubMesh = -1;
			ClearElementSelection();
		}
		bEdited = DrawMeshContextMenu( nodeIndex );
		ImGui::EndPopup();
	}

	if( !bOpen )
		return;

	for( int subMeshIndex = 0; subMeshIndex < static_cast<int>( mesh.subMeshes.size() ) && !bEdited; ++subMeshIndex )
	{
		const SubMeshData& subMesh       = mesh.subMeshes[subMeshIndex];
		const std::string  subMeshLabel  = std::string( GetSlotLabel( subMesh.materialSlot ) ) + "  " + std::to_string( subMesh.indexCount / 3 ) + " tris";
		const bool         bSelected     = nodeIndex == m_SelectedNode && subMeshIndex == m_SelectedSubMesh;
		const int          subMeshItemId = nodeIndex * 1000 + subMeshIndex;

		ImGui::PushID( subMeshItemId );
		if( ImGui::Selectable( subMeshLabel.c_str(), bSelected ) )
		{
			m_SelectedNode    = nodeIndex;
			m_SelectedSubMesh = subMeshIndex;
			ClearElementSelection();
		}

		if( ImGui::BeginPopupContextItem() )
		{
			if( ImGui::IsWindowAppearing() )
			{
				m_SelectedNode    = nodeIndex;
				m_SelectedSubMesh = subMeshIndex;
				ClearElementSelection();
			}
			bEdited = DrawSubMeshContextMenu( nodeIndex, subMeshIndex );
			ImGui::EndPopup();
		}
		ImGui::PopID();
	}

	for( u64 i = 0; i < children.size() && !bEdited; ++i )
	{
		DrawNodeRow( children[i], bEdited, bSkeleton );
	}

	ImGui::TreePop();
}

void ModelEditor::DrawModelPanel()
{
	if( ImGui::Begin( kModelWindow ) )
	{
		if( m_Model.IsEmpty() )
		{
			ImGui::TextDisabled( "No model, use File > Open or Import" );
		}
		else
		{
			// Note: A star after the name while there are changes to save
			ImGui::Text( "%s%s", m_Model.GetName().c_str(), m_Model.IsModified() ? " *" : "" );
			ImGui::TextDisabled( "%s", m_Model.GetSourcePath().c_str() );
			ImGui::Separator();

			// Note: Two sections, the meshes and groups, then the skeleton when there are bones, each a hierarchy from
			// its roots. A node whose parent is in the other section starts its own tree. An edit from a row's menu
			// rebuilds it, so drawing stops there for this frame
			const ModelAsset& asset  = m_Model.GetAsset();
			const bool        bBones = std::any_of( asset.nodes.begin(), asset.nodes.end(), []( const ModelNode& node ) { return node.IsBone(); } );
			bool              bEdited = false;
			auto drawSection = [&]( bool bSkeleton ) {
				for( int nodeIndex = 0; nodeIndex < static_cast<int>( asset.nodes.size() ) && !bEdited; ++nodeIndex )
				{
					const ModelNode& node    = asset.nodes[nodeIndex];
					const bool       bIsRoot = node.parent >= asset.nodes.size() || asset.nodes[node.parent].IsBone() != bSkeleton;
					if( node.IsBone() == bSkeleton && bIsRoot )
					{
						DrawNodeRow( nodeIndex, bEdited, bSkeleton );
					}
				}

				// Note: Clicking empty space clears the selection
				if( ImGui::IsWindowHovered() && ImGui::IsMouseClicked( ImGuiMouseButton_Left ) && !ImGui::IsAnyItemHovered() )
				{
					m_SelectedNode    = -1;
					m_SelectedSubMesh = -1;
					ClearElementSelection();
				}
			};

			ImGui::SeparatorText( "Meshes" );
			// Note: With a skeleton below, the meshes take the height of their rows, up to half the panel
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

				// Note: The toolbar, the first button lit while the bones are drawn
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
				ShowTooltip( "Colours the skinned meshes by how much the last selected bone moves them, blue for none to red for all. Shown at rest" );

				if( ImGui::BeginChild( "##Skeleton" ) )
				{
					drawSection( true );
				}
				ImGui::EndChild();
				m_SkeletonOpenRequest = 0;
			}
		}
	}
	ImGui::End();
}

void ModelEditor::DrawRenamePopup()
{
	if( m_bRenameRequested )
	{
		m_bRenameRequested = false;
		ImGui::OpenPopup( kRenamePopup );
	}

	if( ImGui::BeginPopupModal( kRenamePopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		if( DrawNamePrompt( "Rename", m_RenameName, sizeof( m_RenameName ) ) )
		{
			RenameMesh( m_RenameMeshIndex, m_RenameName );
		}
		ImGui::EndPopup();
	}
}

void ModelEditor::RequestMaterialEdit( const std::string& materialName )
{
	// Note: The model's own materials come first, as drawing looks them up first
	if( const MaterialData* material = m_Model.GetAsset().FindMaterial( materialName ) )
	{
		m_EditedMaterial         = *material;
		m_bEditingModelMaterial  = true;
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
	ShowWrappedNote( m_bEditingModelMaterial ? "Stored in the model. Apply makes it an undo step, saved with the model" : "In a .mtl library of the project. Apply writes it to its file, every model using it changes" );
	if( !m_bEditingModelMaterial )
	{
		ImGui::TextDisabled( "%s.mtl", m_EditedLibrary.c_str() );
	}
	ImGui::Separator();

	const float fieldWidth = 320.0f * GetDisplayScale();
	ImGui::PushItemWidth( fieldWidth );

	ImGui::SeparatorText( "Colour" );
	Inspector::PropertyLabel( "Colour" );
	ImGui::ColorEdit3( "##Colour", &material.diffuseColor.r );
	ShowTooltip( "The surface's colour, multiplied by the colour texture when there is one" );
	DrawTexturePicker( "Colour texture", material.diffuseTexture, "The surface's colour, its alpha the cut-out when there is no mask" );
	DrawTexturePicker( "Cut-out mask", material.opacityTexture, "Pixels the mask marks as see-through aren't drawn, like the gaps between leaves. Its alpha, or its red channel for a grey mask" );
	DrawTexturePicker( "Normal map", material.normalTexture, "Bends the surface's lighting with a tangent-space normal map" );

	ImGui::SeparatorText( "Emissive" );
	bool bEmissiveColor = material.emissiveColor.has_value();
	Inspector::PropertyLabel( "Emissive colour" );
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
	DrawTexturePicker( "Emissive texture", material.emissiveTexture, "Where the surface glows and in which colour, black gives off nothing" );

	// Note: FBX's materials are Phong ones, they have no place for these, so only library materials change them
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

	// Note: Updated where it is loaded, so every model drawing with it changes at once, then written to its file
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

void ModelEditor::RequestNewMaterial( int meshIndex, int subMeshIndex )
{
	m_NewMaterialMeshIndex  = meshIndex;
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
		ImGui::TextDisabled( "Saved as materials/<name>.mtl in the project" );
		if( DrawNamePrompt( "Create", m_NewMaterialName, sizeof( m_NewMaterialName ) ) )
		{
			CreateMaterial( m_NewMaterialName, m_NewMaterialMeshIndex, m_NewMaterialSubMesh );
		}
		ImGui::EndPopup();
	}
}

bool ModelEditor::CreateMaterial( const std::string& name, int meshIndex, int subMeshIndex )
{
	// Note: .mtl names end at a space, and a name the model can already find would be hidden by the other one
	ResourceManager&             manager = App::GetSession().GetResourceManager();
	const std::vector<std::string> taken = GetMaterialChoices( m_Model.GetDrawData() );
	if( name.empty() || name.find_first_of( " \t" ) != std::string::npos || std::find( taken.begin(), taken.end(), name ) != taken.end() ||
	    manager.FindResource<Material>( name ) != nullptr || manager.GetAppPath().empty() )
	{
		GAIA_ERROR( "Model Editor: can't make a material called {}, the name is taken, has spaces, or there is no project folder", name );
		return false;
	}

	const std::filesystem::path folder = std::filesystem::path( manager.GetAppPath() ) / "materials";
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

	// Note: The model names the new library and the sub-mesh uses its material, one undo step
	const std::string libraryFile = name + ".mtl";
	const bool        bApplied    = ApplyEdit( "New Material", [&]( ModelAsset& asset ) {
        if( std::find( asset.materialLibraries.begin(), asset.materialLibraries.end(), libraryFile ) == asset.materialLibraries.end() )
        {
            asset.materialLibraries.push_back( libraryFile );
        }
        const u32 geometry = meshIndex >= 0 && meshIndex < static_cast<int>( asset.nodes.size() ) ? asset.nodes[meshIndex].geometry : ModelNode::kNoIndex;
        if( geometry < asset.geometries.size() && subMeshIndex >= 0 )
        {
            ModelOperations::SetMaterialSlot( asset.geometries[geometry], static_cast<u64>( subMeshIndex ), name );
        }
        return true;
    } );
	if( !bApplied )
		return false;

	GAIA_INFO( "Model Editor: made material {} in {}", name, path.string() );
	m_SelectedNode    = meshIndex;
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
			// Note: What the selection is, then moving it, then what can be done with it. Each section gets its own ID
			// scope, so the same label can show in two of them. The whole model's tools are in the Asset tab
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
	// Note: A vertex, edge or face also selects its mesh and sub-mesh for the Model panel, but only shows its own
	static const PolygonMesh     kNoGeometry;
	const PolygonMesh&           mesh   = GetSelectedGeometry() != nullptr ? *GetSelectedGeometry() : kNoGeometry;
	const std::vector<MeshData>& meshes = m_Model.GetDrawData().meshes;
	const char*                  title  = nullptr;
	if( HasElementSelection() )
	{
		title = ModelSelection::GetModeName( m_SelectionMode );
	}
	else if( m_SelectedNode >= 0 )
	{
		const ModelNode& node = m_Model.GetAsset().nodes[m_SelectedNode];
		title                 = m_SelectedSubMesh >= 0 ? "Sub-mesh" : ( node.geometry != ModelNode::kNoIndex ? "Mesh" : ( node.IsBone() ? "Bone" : "Node" ) );
	}
	else
	{
		ShowWrappedNote( "Nothing selected. Click the model or a row of the Model panel, the Asset tab has the whole model's tools" );
		return;
	}

	PushGreyHeaders();
	const bool bOpen = ImGui::CollapsingHeader( title, ImGuiTreeNodeFlags_DefaultOpen );
	PopGreyHeaders();
	if( !bOpen )
		return;

	// Note: In the node's own space, where its geometry is, before the pending transform
	if( m_SelectedVertex != PolygonCorner::kNoIndex )
	{
		const Vec3& position = mesh.positions[m_SelectedVertex];
		ImGui::Text( "Vertex %u", m_SelectedVertex );
		ImGui::Text( "Position %.4f, %.4f, %.4f", position.x, position.y, position.z );
		ImGui::Text( "In %u faces", ModelSelection::CountFacesAtVertex( mesh, m_SelectedVertex ) );

		// Note: The bones moving it and how much, from its geometry's skin
		const ModelAsset& asset = m_Model.GetAsset();
		const ModelSkin*  skin  = asset.FindSkin( asset.nodes[m_SelectedNode].geometry );
		if( skin != nullptr && m_SelectedVertex < mesh.weights.size() )
		{
			ImGui::Text( "Moved by %llu bones", static_cast<unsigned long long>( mesh.weights[m_SelectedVertex].size() ) );
		}
		return;
	}

	if( m_bEdgeSelected )
	{
		const Vec3 along = mesh.positions[m_SelectedEdge.b] - mesh.positions[m_SelectedEdge.a];
		ImGui::Text( "Edge between vertices %u and %u", m_SelectedEdge.a, m_SelectedEdge.b );
		ImGui::Text( "Length %.4f", sqrtf( along.LengthSq() ) );
		return;
	}

	if( m_SelectedFace != PolygonCorner::kNoIndex )
	{
		const Polygon& polygon = mesh.polygons[m_SelectedFace];
		ImGui::Text( "Face %u", m_SelectedFace );
		ImGui::Text( "%u corners, %u triangles", polygon.cornerCount, polygon.cornerCount - 2 );
		ImGui::Text( "Material %s", GetSlotLabel( polygon.materialSlot ) );
		ImGui::SameLine();
		if( ImGui::SmallButton( "Edit" ) )
		{
			RequestMaterialEdit( polygon.materialSlot );
		}
		ShowTooltip( "Opens the face's material to change its colours and textures" );
		return;
	}

	const int       meshIndex = m_SelectedNode;
	const MeshData& meshData  = meshes[meshIndex];
	if( m_SelectedSubMesh >= 0 )
	{
		// Note: A sub-mesh has no name of its own, it is the part of its mesh drawn with one material
		const SubMeshData& subMesh = meshData.subMeshes[m_SelectedSubMesh];
		ImGui::Text( "In mesh %s", meshData.name.empty() ? "(unnamed)" : meshData.name.c_str() );
		ImGui::Text( "%u triangles", subMesh.indexCount / 3 );

		// Note: Room on the right of the list for the two buttons
		const float buttonsWidth = ImGui::CalcTextSize( "Edit New" ).x + ImGui::GetStyle().FramePadding.x * 4.0f + ImGui::GetStyle().ItemSpacing.x * 2.0f;
		ImGui::SetNextItemWidth( Max( ImGui::GetContentRegionAvail().x - buttonsWidth - ImGui::CalcTextSize( "Material" ).x - ImGui::GetStyle().ItemInnerSpacing.x, 60.0f ) );
		const bool bMaterialOpen = ImGui::BeginCombo( "##Material", GetSlotLabel( subMesh.materialSlot ) );
		ShowTooltip( "Draws the sub-mesh with another of the model's materials or its .mtl libraries'. It joins a sub-mesh of the same mesh that already uses it" );
		if( bMaterialOpen )
		{
			DrawMaterialChoices( meshIndex, m_SelectedSubMesh );
			ImGui::EndCombo();
		}
		ImGui::SameLine();
		if( ImGui::Button( "Edit" ) )
		{
			RequestMaterialEdit( subMesh.materialSlot );
		}
		ShowTooltip( "Opens the material to change its colours and textures" );
		ImGui::SameLine();
		if( ImGui::Button( "New" ) )
		{
			RequestNewMaterial( meshIndex, m_SelectedSubMesh );
		}
		ShowTooltip( "Makes a new material in the project's materials folder, in a .mtl of its own, and gives it to the sub-mesh" );
		ImGui::SameLine();
		ImGui::TextUnformatted( "Material" );
		return;
	}

	// Note: The name field starts from the mesh's name whenever another mesh is selected or it is renamed elsewhere
	if( m_MeshNameIndex != meshIndex )
	{
		m_MeshNameIndex = meshIndex;
		std::strncpy( m_MeshName, meshData.name.c_str(), sizeof( m_MeshName ) - 1 );
		m_MeshName[sizeof( m_MeshName ) - 1] = '\0';
	}

	Inspector::PropertyLabel( "Name" );
	ImGui::InputText( "##Name", m_MeshName, sizeof( m_MeshName ) );
	ShowTooltip( "Renames the mesh once you press Enter or click away, F2 and the Model panel's menu rename it too" );
	if( ImGui::IsItemDeactivatedAfterEdit() )
	{
		RenameMesh( meshIndex, m_MeshName );
	}
	if( m_Model.GetAsset().nodes[meshIndex].geometry != ModelNode::kNoIndex )
	{
		ImGui::Text( "%llu sub-meshes, %llu triangles", static_cast<unsigned long long>( meshData.subMeshes.size() ), static_cast<unsigned long long>( GetMeshTriangleCount( meshData ) ) );
	}

	// Note: What the file says the node is, and how it takes part in skinning, read only for now
	const ModelAsset& asset = m_Model.GetAsset();
	const ModelNode&  node  = asset.nodes[meshIndex];
	if( !node.type.empty() )
	{
		ImGui::Text( "Type %s%s", node.type.c_str(), node.IsBone() ? " (bone)" : "" );
	}
	if( const ModelSkin* skin = asset.FindSkin( node.geometry ) )
	{
		ImGui::Text( "Skinned to %llu bones", static_cast<unsigned long long>( skin->bones.size() ) );
	}

	u64 movedVertices = 0;
	u64 movedMeshes   = 0;
	for( const ModelSkin& skin : asset.skins )
	{
		for( u32 bone = 0; bone < skin.bones.size(); ++bone )
		{
			if( skin.bones[bone].node != static_cast<u32>( meshIndex ) || skin.geometry >= asset.geometries.size() )
				continue;

			++movedMeshes;
			for( const std::vector<VertexWeight>& weights : asset.geometries[skin.geometry].weights )
			{
				movedVertices += std::any_of( weights.begin(), weights.end(), [bone]( const VertexWeight& weight ) { return weight.bone == bone && weight.weight > 0.0f; } ) ? 1 : 0;
			}
		}
	}
	if( movedMeshes > 0 )
	{
		ImGui::Text( "Moves %llu vertices of %llu meshes", static_cast<unsigned long long>( movedVertices ), static_cast<unsigned long long>( movedMeshes ) );
	}
	if( node.bindPose.has_value() )
	{
		ImGui::TextDisabled( "In the bind pose" );
	}
}

void ModelEditor::DrawSelectionOperations()
{
	// Note: Vertices and edges only move, which Transform does
	const bool bFace    = m_SelectedFace != PolygonCorner::kNoIndex;
	const bool bSubMesh = !HasElementSelection() && m_SelectedNode >= 0 && m_SelectedSubMesh >= 0;
	const bool bMesh    = !HasElementSelection() && m_SelectedNode >= 0 && m_SelectedSubMesh < 0;
	if( !bFace && !bSubMesh && !bMesh )
		return;

	PushGreyHeaders();
	const bool bOpen = ImGui::CollapsingHeader( "Operations", ImGuiTreeNodeFlags_DefaultOpen );
	PopGreyHeaders();
	if( !bOpen )
		return;

	if( bFace )
	{
		Inspector::EditSlider( "Flat angle", m_FlatAngle, 0.0f, 45.0f, "%.1f deg" );
		ShowTooltip( "How much neighbouring faces may bend and still count as flat, for merging them" );

		// Note: The face stays selected, now the joined polygon
		if( ToolButton( "Merge flat neighbours", "Joins this face with the neighbours that lie flat against it into convex polygons, like Blender's Limited Dissolve. Not across UV seams, mirrored textures or materials. The joined face is smoothed again with the Auto Smooth angle" ) )
		{
			const u32        face           = m_SelectedFace;
			const float      angle          = m_FlatAngle;
			const float      smoothingAngle = m_AutoSmoothAngle;
			std::vector<u32> joined;
			if( ApplyGeometryEdit( "Merge Flat Faces", m_SelectedNode, [face, angle, smoothingAngle, &joined]( PolygonMesh& mesh ) { return ModelOperations::MergeFlatFaces( mesh, angle, smoothingAngle, { face }, &joined ) > 0; } ) && !joined.empty() )
			{
				m_SelectedFace = joined[0];
			}
		}

		// Note: The first triangle stays selected, a triangle has nothing to cut
		ImGui::BeginDisabled( GetSelectedGeometry()->polygons[m_SelectedFace].cornerCount <= 3 );
		if( ToolButton( "Triangulate", "Cuts this face into triangles, like Blender's Triangulate Faces, the same way drawing already does, so nothing on screen moves" ) )
		{
			const u32        face = m_SelectedFace;
			std::vector<u32> firstTriangles;
			if( ApplyGeometryEdit( "Triangulate", m_SelectedNode, [face, &firstTriangles]( PolygonMesh& mesh ) { return ModelOperations::Triangulate( mesh, { face }, &firstTriangles ) > 0; } ) && !firstTriangles.empty() )
			{
				m_SelectedFace = firstTriangles[0];
			}
		}
		ImGui::EndDisabled();
	}

	// Note: As the Asset tab's Auto Smooth, the same angle, but only for this mesh or sub-mesh, for a part whose file
	// normals are wrong while the rest are fine
	if( ( bMesh || bSubMesh ) && GetSelectedGeometry() != nullptr )
	{
		Inspector::EditSlider( "Smooth angle", m_AutoSmoothAngle, 0.0f, 180.0f, "%.0f deg" );
		ShowTooltip( "Faces meeting at up to this angle look smooth, sharper edges stay hard. 0 gives flat faces, 180 smooths everything. Shared with the Asset tab and the edits that smooth again" );
		if( ToolButton( "Auto Smooth", bMesh ? "Works out this mesh's normals from its faces with the smooth angle, replacing the ones it has, like Blender's Auto Smooth" : "Works out this sub-mesh's normals from its faces with the smooth angle, replacing the ones it has, like Blender's Auto Smooth" ) )
		{
			const float            angle    = m_AutoSmoothAngle;
			const std::vector<u32> polygons = ModelSelection::GetMeshPolygons( *GetSelectedGeometry(), m_SelectedSubMesh );
			ApplyGeometryEdit( "Auto Smooth", m_SelectedNode, [angle, &polygons]( PolygonMesh& mesh ) {
				ModelOperations::AutoSmooth( mesh, angle, polygons );
				return !polygons.empty();
			} );
		}

		// Note: Faces only join within one mesh and material, so starting from this part's faces keeps the merge in it
		ImGui::Separator();
		Inspector::EditSlider( "Flat angle", m_FlatAngle, 0.0f, 45.0f, "%.1f deg" );
		ShowTooltip( "How much neighbouring faces may bend and still count as flat, for merging them" );
		if( ToolButton( "Merge flat faces", bMesh ? "Joins this mesh's neighbouring faces that lie flat against each other into convex polygons, like Blender's Limited Dissolve. Not across UV seams, mirrored textures or materials. Joined faces are smoothed again with the smooth angle" : "Joins this sub-mesh's neighbouring faces that lie flat against each other into convex polygons, like Blender's Limited Dissolve. Not across UV seams or mirrored textures. Joined faces are smoothed again with the smooth angle" ) )
		{
			const float            flatAngle      = m_FlatAngle;
			const float            smoothingAngle = m_AutoSmoothAngle;
			const std::vector<u32> polygons       = ModelSelection::GetMeshPolygons( *GetSelectedGeometry(), m_SelectedSubMesh );
			ApplyGeometryEdit( "Merge Flat Faces", m_SelectedNode, [flatAngle, smoothingAngle, &polygons]( PolygonMesh& mesh ) { return !polygons.empty() && ModelOperations::MergeFlatFaces( mesh, flatAngle, smoothingAngle, polygons ) > 0; } );
		}
	}

	if( bSubMesh )
	{
		const int meshIndex    = m_SelectedNode;
		const int subMeshIndex = m_SelectedSubMesh;
		ImGui::BeginDisabled( m_Model.GetDrawData().meshes[meshIndex].subMeshes.size() < 2 );
		if( ToolButton( "Split into its own mesh", "Moves the sub-mesh into a new mesh placed after this one. Needs at least two sub-meshes" ) )
		{
			SplitSubMesh( meshIndex, subMeshIndex );
		}
		ImGui::EndDisabled();
	}

	if( bMesh )
	{
		const int meshIndex = m_SelectedNode;
		// Note: A bone or group goes the same way, its children move up to its parent
		const ModelNode& node = m_Model.GetAsset().nodes[meshIndex];
		const bool       bHasGeometry = node.geometry != ModelNode::kNoIndex;
		const char*      label        = bHasGeometry ? "Delete mesh" : ( node.IsBone() ? "Delete bone" : "Delete node" );
		const char*      tooltip      = bHasGeometry ? "Removes the mesh's faces, and the vertices only they used"
		                                             : ( node.IsBone() ? "Removes the bone, its children move up to its parent. The vertices it moved keep their other bones, their weights scaled back to a whole, and its animation goes"
		                                                               : "Removes the node, its children move up to its parent" );
		if( ToolButton( label, tooltip ) )
		{
			DeleteMesh( meshIndex );
		}

		// Note: Bones are added at rest, where the skeleton is shown as bound
		if( !bHasGeometry )
		{
			ImGui::BeginDisabled( GetShownClip() != nullptr );
			if( ToolButton( "Add child bone", "Adds a bone under this one, carrying on the way it points, and selects it. Pick Rest in the Asset tab to add bones" ) )
			{
				AddBoneUnder( static_cast<u32>( meshIndex ) );
			}
			ImGui::EndDisabled();
		}
	}
}

void ModelEditor::AddBoneUnder( u32 parent )
{
	const ModelAsset& asset       = m_Model.GetAsset();
	Matrix44          modelMatrix = Matrix44();
	if( parent < asset.nodes.size() )
	{
		// Note: As long as the parent's own bone, the way it points, or a tenth of a metre along its Y
		modelMatrix          = GetPosedModelMatrix( parent );
		const Vec3 joint     = Vec3( modelMatrix.col[3] );
		const u32  grandpa   = asset.nodes[parent].parent;
		Vec3       along     = Vec3( modelMatrix.col[1] ).Normalized() * Scalar( 0.1f );
		if( grandpa < asset.nodes.size() && asset.nodes[grandpa].IsBone() )
		{
			const Vec3 fromGrandpa = joint - Vec3( GetPosedModelMatrix( grandpa ).col[3] );
			along                  = fromGrandpa.LengthSq() > 1e-12f ? fromGrandpa : along;
		}
		modelMatrix.col[3] = Vec4( joint + along, 1.0f );
	}

	u32 added = ModelNode::kNoIndex;
	if( ApplyEdit( "Add Bone", [parent, &modelMatrix, &added]( ModelAsset& edited ) {
		    added = ModelOperations::AddBone( edited, parent, modelMatrix );
		    return added != ModelNode::kNoIndex;
	    } ) )
	{
		m_SelectedNode    = static_cast<int>( added );
		m_SelectedSubMesh = -1;
		ClearElementSelection();
		m_bRevealSelection = true;
	}
}

void ModelEditor::DrawWeightTools()
{
	// Note: For selected vertices of a mesh, in a model with bones
	const PolygonMesh* geometry = GetSelectedGeometry();
	const ModelAsset&  asset    = m_Model.GetAsset();
	const bool         bBones   = std::any_of( asset.nodes.begin(), asset.nodes.end(), []( const ModelNode& node ) { return node.IsBone(); } );
	if( geometry == nullptr || !bBones )
		return;

	const std::vector<u32> positions = GetSelectedPositions();
	if( positions.empty() )
		return;

	PushGreyHeaders();
	const bool bOpen = ImGui::CollapsingHeader( "Weights", ImGuiTreeNodeFlags_DefaultOpen );
	PopGreyHeaders();
	if( !bOpen )
		return;

	// Note: Each bone moving any of them, with its average weight over them
	const int        nodeIndex = m_SelectedNode;
	const ModelSkin* skin      = asset.FindSkin( asset.nodes[nodeIndex].geometry );
	std::vector<float> totals( skin != nullptr ? skin->bones.size() : 0, 0.0f );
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
	for( u32 bone = 0; bone < totals.size(); ++bone )
	{
		const u32 boneNode = skin->bones[bone].node;
		if( totals[bone] <= 0.0f || boneNode >= asset.nodes.size() )
			continue;

		bAny = true;
		ImGui::PushID( static_cast<int>( bone ) );
		float weight = totals[bone] / static_cast<float>( positions.size() );
		ImGui::SetNextItemWidth( ImGui::GetContentRegionAvail().x * 0.5f );
		if( ImGui::SliderFloat( "##weight", &weight, 0.0f, 1.0f, "%.3f", ImGuiSliderFlags_AlwaysClamp ) )
		{
			if( !m_Model.IsLiveEditing() )
			{
				m_Model.BeginLiveEdit( "Set Weight" );
			}
			m_Model.UpdateLiveEdit( [nodeIndex, &positions, boneNode, weight]( ModelAsset& edited ) { ModelOperations::SetBoneWeight( edited, nodeIndex, positions, boneNode, weight ); } );
		}
		ImGui::SameLine();
		if( ImGui::SmallButton( "x" ) )
		{
			ApplyEdit( "Remove Weight", [nodeIndex, &positions, boneNode]( ModelAsset& edited ) { return ModelOperations::SetBoneWeight( edited, nodeIndex, positions, boneNode, 0.0f ); } );
		}
		ShowTooltip( "Takes the bone off these vertices, the other bones make up the rest" );
		ImGui::SameLine();
		if( ImGui::Selectable( asset.nodes[boneNode].name.c_str(), static_cast<int>( boneNode ) == m_WeightBone ) )
		{
			m_WeightBone = static_cast<int>( boneNode );
		}
		ShowTooltip( "Shows this bone in the weight view" );
		ImGui::PopID();
	}
	if( !bAny )
	{
		ImGui::TextDisabled( positions.size() == 1 ? "No bone moves it, it follows its mesh" : "No bone moves them, they follow their mesh" );
	}

	// Note: Assigning puts a bone on every selected vertex at the weight, like Blender's Assign
	ImGui::Separator();
	Inspector::EditSlider( "Weight", m_AssignWeight, 0.0f, 1.0f, "%.3f" );
	ShowTooltip( "What Assign gives the bone" );
	Inspector::PropertyLabel( "Assign to" );
	if( ImGui::BeginCombo( "##Assign to", "Pick a bone" ) )
	{
		for( u32 boneNode = 0; boneNode < asset.nodes.size(); ++boneNode )
		{
			if( !asset.nodes[boneNode].IsBone() )
				continue;

			ImGui::PushID( static_cast<int>( boneNode ) );
			if( ImGui::Selectable( asset.nodes[boneNode].name.c_str() ) )
			{
				const float weight = m_AssignWeight;
				ApplyEdit( "Assign Weight", [nodeIndex, &positions, boneNode, weight]( ModelAsset& edited ) { return ModelOperations::SetBoneWeight( edited, nodeIndex, positions, boneNode, weight ); } );
				m_WeightBone = static_cast<int>( boneNode );
			}
			ImGui::PopID();
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "Gives the selected vertices that bone at the weight, the other bones scaled to make up the rest. The mesh gets a skin when it has none" );

	if( ToolButton( "Normalize", "Scales each selected vertex's weights to add up to 1" ) )
	{
		ApplyEdit( "Normalize Weights", [nodeIndex, &positions]( ModelAsset& edited ) { return ModelOperations::NormalizeWeights( edited, nodeIndex, positions ); } );
	}
}

void ModelEditor::DrawWeights( const Matrix44& transform )
{
	// Note: At rest only, the meshes are drawn posed while a clip is shown
	const ModelAsset& asset = m_Model.GetAsset();
	if( GetShownClip() != nullptr || m_WeightBone < 0 || m_WeightBone >= static_cast<int>( asset.nodes.size() ) )
		return;

	// Note: Each face is drawn a little out from the model's own, a thousandth of its size, so the two don't fight
	const float lift = m_Model.GetDrawData().GetBoundingVolume().GetRadius() * 0.001f;

	for( const ModelSkin& skin : asset.skins )
	{
		const u32 meshNode = asset.FindGeometryNode( skin.geometry );
		u32       bone     = ~0u;
		for( u32 i = 0; i < skin.bones.size(); ++i )
		{
			bone = skin.bones[i].node == static_cast<u32>( m_WeightBone ) ? i : bone;
		}
		if( meshNode >= asset.nodes.size() || skin.geometry >= asset.geometries.size() )
			continue;

		const PolygonMesh& mesh   = asset.geometries[skin.geometry];
		const Matrix44     matrix = transform * asset.GetGeometryMatrix( meshNode );
		auto weightAt = [&]( u32 position ) {
			float weight = 0.0f;
			for( const VertexWeight& entry : position < mesh.weights.size() ? mesh.weights[position] : std::vector<VertexWeight>() )
			{
				weight += entry.bone == bone ? entry.weight : 0.0f;
			}
			return weight;
		};
		auto colourOf = []( float weight ) {
			// Note: Blue, green then red, as Blender shows weights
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
			const u32  firstPosition = mesh.corners[polygon.firstCorner].position;
			const Vec3 first         = Vec3( matrix * Vec4( mesh.positions[firstPosition], 1.0f ) );
			for( u32 i = 1; i + 1 < polygon.cornerCount; ++i )
			{
				const u32   b      = mesh.corners[polygon.firstCorner + i].position;
				const u32   c      = mesh.corners[polygon.firstCorner + i + 1].position;
				const float weight = ( weightAt( firstPosition ) + weightAt( b ) + weightAt( c ) ) / 3.0f;
				const Vec3  second = Vec3( matrix * Vec4( mesh.positions[b], 1.0f ) );
				const Vec3  third  = Vec3( matrix * Vec4( mesh.positions[c], 1.0f ) );
				const Vec3  normal = Cross( second - first, third - first );
				const Vec3  out    = normal.LengthSq() > 0.0f ? normal.Normalized() * Scalar( lift ) : Vec3::V_Zero;
				debugDraw::DrawTriangle( first + out, second + out, third + out, colourOf( weight ) );
			}
		}
	}
}

void ModelEditor::DrawTransformTools()
{
	PushGreyHeaders();
	const bool bOpen = ImGui::CollapsingHeader( "Transform", ImGuiTreeNodeFlags_DefaultOpen );
	PopGreyHeaders();
	if( !bOpen )
		return;

	if( m_SelectedNode >= 0 && GetSelectedGeometry() == nullptr )
	{
		DrawNodeTransformTools();
		return;
	}

	// Note: The same target as the gizmo: the selection around its centre, its vertices moving as the fields change, or
	// the whole model's pending transform with nothing selected, which only changes the model once applied
	const u64  selectedCount = GetSelectedPositions().size();
	const bool bSelection    = selectedCount > 0;
	const std::string note = bSelection ? "Moves the " + std::to_string( selectedCount ) + " selected vertices around their centre" : std::string( "Moves the whole model, Apply bakes it into the vertices" );
	ShowWrappedNote( note.c_str() );

	Transform transform;
	GetGizmoTarget( transform );
	if( !IsSameRotation( transform.rotation, m_EulerSource ) )
	{
		m_EulerSource = transform.rotation;
		m_EulerAngles = EulerFromQuat( transform.rotation );
	}

	bool bChanged = Inspector::EditVec3( "Position", transform.position );
	ShowTooltip( bSelection ? "Where the selection's centre is, moving it moves the selected vertices" : "Moves the model, only on screen until Apply" );
	if( Inspector::EditVec3( "Rotation", m_EulerAngles, 0.5f ) )
	{
		transform.rotation = QuatFromEuler( m_EulerAngles );
		m_EulerSource      = transform.rotation;
		bChanged           = true;
	}
	ShowTooltip( bSelection ? "Turns the selected vertices around their centre, in degrees around X, Y and Z, back to 0 once let go" : "Turns the model, in degrees around X, Y and Z, only on screen until Apply" );
	bChanged |= Inspector::EditVec3( "Scale", transform.scale, 0.01f );
	ShowTooltip( bSelection ? "Scales the selected vertices around their centre, back to 1 once let go" : "Scales the model along X, Y and Z, only on screen until Apply" );

	// Note: Each change of a field is one undo step, kept once the field is let go
	if( bChanged )
	{
		SetGizmoTarget( transform );
	}

	if( bSelection )
		return;

	const bool bPending = !IsIdentity( transform );
	ImGui::BeginDisabled( !bPending );
	if( ImGui::Button( "Apply" ) )
	{
		ApplyPendingTransform();
	}
	ShowTooltip( "Bakes the position, rotation and scale into the vertices, then sets them back to none" );
	ImGui::SameLine();
	if( ImGui::Button( "Reset" ) )
	{
		SetPendingTransform( Transform() );
	}
	ShowTooltip( "Drops the position, rotation and scale without changing the vertices" );
	ImGui::EndDisabled();
}

void ModelEditor::DrawNodeTransformTools()
{
	// Note: Its place inside its parent as both are shown, in the file's units, so a bound bone shows where it was bound
	const ModelAsset& asset       = m_Model.GetAsset();
	const u32         nodeIndex   = static_cast<u32>( m_SelectedNode );
	const ModelNode&  node        = asset.nodes[nodeIndex];
	const Matrix44    parentModel = node.parent < asset.nodes.size() ? GetPosedModelMatrix( node.parent ) : asset.fileToModel;
	Transform         local       = Transform::FromMatrix44( parentModel.Inverse() * GetPosedModelMatrix( nodeIndex ) );
	const bool        bReadOnly   = GetShownClip() != nullptr && !m_bAutoKey;

	if( GetShownClip() != nullptr )
	{
		const std::string note = bReadOnly ? std::string( "Where it is in the clip's pose, inside its parent. Turn Auto Key on in the Timeline to key it, or pick Rest to move it" )
		                                   : "Where it is in the clip's pose, inside its parent. Changing it keys it at frame " + std::to_string( GetCurrentFrame() ) + ", Auto Key";
		ShowWrappedNote( note.c_str() );
	}
	else if( node.bindPose.has_value() )
	{
		ShowWrappedNote( "Where the bone was bound, inside its parent, in the file's units. Moving it moves its children and ties the skin to it where it now is, the mesh stays as it is" );
	}
	else
	{
		ShowWrappedNote( "Where the node sits inside its parent, in the file's units, its children moving with it" );
	}

	if( !IsSameRotation( local.rotation, m_EulerSource ) )
	{
		m_EulerSource = local.rotation;
		m_EulerAngles = EulerFromQuat( local.rotation );
	}

	ImGui::BeginDisabled( bReadOnly );
	const char* verb = nullptr;
	if( Inspector::EditVec3( "Position", local.position ) )
	{
		verb = "Move";
	}
	if( Inspector::EditVec3( "Rotation", m_EulerAngles, 0.5f ) )
	{
		local.rotation = QuatFromEuler( m_EulerAngles );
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
		MoveSelectedNode( parentModel * local.ToMatrix44(), verb );
	}

	// Note: In metres, through the file's axes and units, the model as it is drawn
	const Vec3 world = Vec3( GetPendingTransform().ToMatrix44() * GetPosedModelMatrix( nodeIndex ) * Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );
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
void ModelEditor::DrawAssetTools()
{
	ShowWrappedNote( "The whole model, whatever is selected" );

	// Note: Presets change the vertices straight away, each as its own undo step
	auto bake = [this]( std::string_view label, const Transform& preset ) {
		const Matrix44 matrix = preset.ToMatrix44();
		ApplyEdit( label, [&matrix]( ModelAsset& asset ) {
			ModelOperations::Transform( asset, matrix );
			return true;
		} );
	};

	ImGui::SeparatorText( "Pivot" );
	const AABB  boundingVolume = m_Model.GetDrawData().GetBoundingVolume();
	const Vec3  center         = boundingVolume.GetCenter();
	const float buttonWidth    = ( ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x ) * 0.5f;

	// Note: Two half-width buttons side by side
	if( ImGui::Button( "To centre", ImVec2( buttonWidth, 0.0f ) ) )
	{
		bake( "Pivot to Centre", Transform( -center, Quat(), Vec3::V_One ) );
	}
	ShowTooltip( "Moves the model so the centre of its bounding volume sits at the origin" );
	ImGui::SameLine();
	if( ImGui::Button( "To base", ImVec2( buttonWidth, 0.0f ) ) )
	{
		bake( "Pivot to Base", Transform( Vec3( -center.x, -boundingVolume.min.y, -center.z ), Quat(), Vec3::V_One ) );
	}
	ShowTooltip( "Moves the model so it stands on the origin, centred in X and Z with its lowest point at Y 0" );

	// Note: The engine works in metres, a model saved in centimetres is 100 times too big and the camera crawls through it.
	// Resizing scales around the origin, then frames the model again so the view follows
	ImGui::SeparatorText( "Units" );
	if( ImGui::Button( "cm to m", ImVec2( buttonWidth, 0.0f ) ) )
	{
		bake( "Centimetres to Metres", Transform( Vec3::V_Zero, Quat(), Vec3( 0.01f, 0.01f, 0.01f ) ) );
		FrameModel();
	}
	ShowTooltip( "Shrinks the model 100 times, for models made in centimetres" );
	ImGui::SameLine();
	if( ImGui::Button( "m to cm", ImVec2( buttonWidth, 0.0f ) ) )
	{
		bake( "Metres to Centimetres", Transform( Vec3::V_Zero, Quat(), Vec3( 100.0f, 100.0f, 100.0f ) ) );
		FrameModel();
	}
	ShowTooltip( "Grows the model 100 times, undoing cm to m" );

	ImGui::SeparatorText( "Geometry" );

	// Note: The slider only sets the angle, the button smooths, as one undo step. Edits that change the surface, like
	// Merge by distance, smooth the polygons they touch with the angle too
	Inspector::EditSlider( "Smooth angle", m_AutoSmoothAngle, 0.0f, 180.0f, "%.0f deg" );
	ShowTooltip( "Faces meeting at up to this angle look smooth, sharper edges stay hard. 0 gives flat faces, 180 smooths everything. Shared with the Inspector and the edits that smooth again" );
	if( ToolButton( "Auto Smooth", "Works out every normal of the model from its faces with the smooth angle, replacing the file's normals, like Blender's Auto Smooth" ) )
	{
		const float angle = m_AutoSmoothAngle;
		ApplyEdit( "Auto Smooth", [angle]( ModelAsset& asset ) {
			ModelOperations::AutoSmooth( asset, angle );
			return true;
		} );
	}

	if( ToolButton( "Flip faces", "Turns every face around, for models that show their inside" ) )
	{
		ApplyEdit( "Flip Faces", []( ModelAsset& asset ) {
			ModelOperations::FlipFaces( asset );
			return true;
		} );
	}

	ImGui::Separator();
	Inspector::EditSlider( "Flat angle", m_FlatAngle, 0.0f, 45.0f, "%.1f deg" );
	ShowTooltip( "How much neighbouring faces may bend and still count as flat, for merging them" );
	if( ToolButton( "Merge flat faces", "Joins every group of neighbouring faces that lie flat against each other into one polygon, like Blender's Limited Dissolve, so a triangulated cube becomes six quads. Flat areas that can't be one convex polygon join into several, and never across UV seams, mirrored textures or materials. Joined faces are smoothed again with the Auto Smooth angle. Drawing still cuts them into triangles" ) )
	{
		const float angle          = m_FlatAngle;
		const float smoothingAngle = m_AutoSmoothAngle;
		ApplyEdit( "Merge Flat Faces", [angle, smoothingAngle]( ModelAsset& asset ) { return ModelOperations::MergeFlatFaces( asset, angle, smoothingAngle ) > 0; } );
	}

	if( ToolButton( "Triangulate faces", "Cuts every face with more than three corners into triangles, like Blender's Triangulate Faces, the same way drawing already does, so nothing on screen moves" ) )
	{
		ApplyEdit( "Triangulate Faces", []( ModelAsset& asset ) { return ModelOperations::Triangulate( asset ) > 0; } );
	}

	ImGui::Separator();
	Inspector::EditSlider( "Merge distance", m_MergeDistance, 0.0f, 0.01f, "%.5f" );
	ShowTooltip( "How close vertices must be to merge, in model units" );

	// Note: Only kept as an undo step when something changed
	if( ToolButton( "Merge by distance", "Merges vertices closer than the distance above into one, like Blender's Merge by Distance, so faces that met at a seam move together" ) )
	{
		const float distance = m_MergeDistance;
		const float angle    = m_AutoSmoothAngle;
		ApplyEdit( "Merge by Distance", [distance, angle]( ModelAsset& asset ) { return ModelOperations::MergeByDistance( asset, distance, angle ) > 0; } );
	}

	if( ToolButton( "Remove unused", "Drops the vertices, UVs and normals no face uses" ) )
	{
		ApplyEdit( "Remove Unused", []( ModelAsset& asset ) { return ModelOperations::RemoveUnused( asset ) > 0; } );
	}

	// Note: A root bone at the model's origin, bones under it come from the Inspector
	ImGui::SeparatorText( "Bones" );
	ImGui::BeginDisabled( GetShownClip() != nullptr );
	if( ToolButton( "Add bone", "Adds a root bone at the model's origin and selects it, to move it and add bones under it. Pick Rest to add bones" ) )
	{
		AddBoneUnder( ModelNode::kNoIndex );
	}
	ImGui::EndDisabled();

	DrawAnimationTools();
}

void ModelEditor::DrawAnimationTools()
{
	const ModelAsset& asset = m_Model.GetAsset();
	if( asset.clips.empty() && asset.skins.empty() )
		return;

	ImGui::SeparatorText( "Animation" );
	ShowWrappedNote( "Clips are played and keyed in the Timeline along the bottom" );

	for( const ModelSkin& skin : asset.skins )
	{
		const u32 node = asset.FindGeometryNode( skin.geometry );
		ImGui::Text( "Skin of %s, %llu bones", node < asset.nodes.size() ? asset.nodes[node].name.c_str() : "(no node)", static_cast<unsigned long long>( skin.bones.size() ) );
	}
	for( const AnimationClip& clip : asset.clips )
	{
		u64 channels = 0;
		u64 keys     = 0;
		for( const AnimationLayer& layer : clip.layers )
		{
			channels += layer.channels.size();
			for( const AnimationChannel& channel : layer.channels )
			{
				for( const std::optional<AnimationCurve>& curve : channel.curves )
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
	return static_cast<double>( AnimationClip::kTicksPerSecond ) / m_Model.GetAsset().frameRate;
}

int ModelEditor::GetCurrentFrame() const
{
	return static_cast<int>( std::lround( m_AnimationTime * m_Model.GetAsset().frameRate ) );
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
	if( asset.clips.empty() )
	{
		ImGui::TextDisabled( "The model has no animation clips" );
		ImGui::End();
		return;
	}

	// Note: The clip, Rest shows the model as it is edited
	const AnimationClip* shown = GetShownClip();
	ImGui::SetNextItemWidth( 160.0f );
	if( ImGui::BeginCombo( "##Clip", shown != nullptr ? shown->name.c_str() : "Rest" ) )
	{
		if( ImGui::Selectable( "Rest", shown == nullptr ) )
		{
			m_AnimationClip   = -1;
			m_bAnimationPlays = false;
		}
		for( int i = 0; i < static_cast<int>( asset.clips.size() ); ++i )
		{
			ImGui::PushID( i );
			if( ImGui::Selectable( asset.clips[i].name.empty() ? "(unnamed clip)" : asset.clips[i].name.c_str(), i == m_AnimationClip ) && i != m_AnimationClip )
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

	const u64  clipIndex = static_cast<u64>( m_AnimationClip );
	const int  endFrame  = static_cast<int>( std::lround( static_cast<double>( shown->stop - shown->start ) / GetTicksPerFrame() ) );
	ImGui::SameLine();
	if( ImGui::Button( m_bAnimationPlays ? "Pause" : "Play" ) )
	{
		m_bAnimationPlays = !m_bAnimationPlays;
	}
	ImGui::SameLine();
	ImGui::TextUnformatted( "Loop" );
	ImGui::SameLine();
	ImGui::Checkbox( "##Loop", &m_bLoopAnimation );

	// Note: Each label before its field, along the row
	ImGui::SameLine();
	ImGui::TextUnformatted( "Frame" );
	ImGui::SameLine();
	int frame = GetCurrentFrame();
	// Note: Room for five digits beside the - and + buttons, which take a square each
	const ImGuiStyle& style = ImGui::GetStyle();
	ImGui::SetNextItemWidth( ImGui::CalcTextSize( "00000" ).x + style.FramePadding.x * 2.0f + ( ImGui::GetFrameHeight() + style.ItemInnerSpacing.x ) * 2.0f );
	if( ImGui::InputInt( "##Frame", &frame ) )
	{
		m_AnimationTime   = static_cast<double>( std::clamp( frame, 0, endFrame ) ) / asset.frameRate;
		m_bAnimationPlays = false;
	}

	ImGui::SameLine();
	ImGui::TextUnformatted( "End" );
	ImGui::SameLine();
	// Note: The field keeps what is typed while it is in use, and sets the end once let go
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
			edited.clips[clipIndex].stop = stop;
			return true;
		} );
	}

	// Note: Keys of the selected node, or of every node with nothing selected
	const u32  keyNode = m_SelectedNode >= 0 ? static_cast<u32>( m_SelectedNode ) : ModelNode::kNoIndex;
	const i64  now     = GetCurrentKeyTime();
	const auto times   = ModelOperations::GetKeyTimes( *shown, keyNode );
	const bool bKeyNow = std::find( times.begin(), times.end(), now ) != times.end();

	ImGui::SameLine();
	ImGui::TextUnformatted( "Auto Key" );
	ImGui::SameLine();
	ImGui::Checkbox( "##AutoKey", &m_bAutoKey );
	ShowTooltip( "Moving, turning or scaling a bone or group while a clip is shown keys it at the current frame, only what changed" );
	ImGui::SameLine();
	ImGui::BeginDisabled( keyNode == ModelNode::kNoIndex );
	if( ImGui::Button( "Key" ) )
	{
		const u32         parent     = asset.nodes[keyNode].parent;
		const Matrix44    parentPose = parent < asset.nodes.size() ? GetPosedModelMatrix( parent ) : asset.fileToModel;
		const ::Transform local      = Transform::FromMatrix44( parentPose.Inverse() * GetPosedModelMatrix( keyNode ) );
		ApplyEdit( "Set Key", [clipIndex, keyNode, now, &local]( ModelAsset& edited ) { return ModelOperations::KeyNodeTransform( edited, clipIndex, keyNode, now, local, true ); } );
	}
	ImGui::EndDisabled();
	ShowTooltip( "Keys the selected node's translation, rotation and scaling at the current frame, as it is now" );
	ImGui::SameLine();
	ImGui::BeginDisabled( !bKeyNow );
	if( ImGui::Button( "Delete Key" ) )
	{
		ApplyEdit( "Delete Keys", [clipIndex, keyNode, now]( ModelAsset& edited ) { return ModelOperations::DeleteKeys( edited, clipIndex, keyNode, now ); } );
	}
	ImGui::EndDisabled();
	ShowTooltip( keyNode == ModelNode::kNoIndex ? "Removes every node's keys at the current frame" : "Removes the selected node's keys at the current frame" );

	ImGui::SameLine();
	ImGui::TextDisabled( keyNode == ModelNode::kNoIndex ? "Keys of every node" : "Keys of %s", keyNode < asset.nodes.size() ? asset.nodes[keyNode].name.c_str() : "" );

	// Note: Under the controls, the keys along the frames or the selected node's curves. Tabs like the docked windows'
	// ones: on a dark strip, the selected tab in the panel's colour with the accent line over it
	const ImVec2 stripStart = ImGui::GetCursorScreenPos();
	ImGui::GetWindowDrawList()->AddRectFilled( stripStart, ImVec2( stripStart.x + ImGui::GetContentRegionAvail().x, stripStart.y + ImGui::GetFrameHeight() ), ImGui::GetColorU32( kColorStrip ) );
	if( ImGui::BeginTabBar( "##TimelineViews", ImGuiTabBarFlags_DrawSelectedOverline ) )
	{
		if( ImGui::BeginTabItem( "Keys" ) )
		{
			DrawKeyTrack( *shown, keyNode );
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

void ModelEditor::DrawKeyTrack( const AnimationClip& clip, u32 keyNode )
{
	const ModelAsset&      asset     = m_Model.GetAsset();
	const u64              clipIndex = static_cast<u64>( m_AnimationClip );
	const double           perFrame  = GetTicksPerFrame();
	const int              endFrame  = Max( 1, static_cast<int>( std::lround( static_cast<double>( clip.stop - clip.start ) / perFrame ) ) );
	const std::vector<i64> times     = ModelOperations::GetKeyTimes( clip, keyNode );

	// Note: Frames run across the track, with room at the ends for the keys there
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

	// Note: A click on a key starts dragging it, anywhere else picks the frame. The frame numbers along the top always
	// pick the frame, and so does the time's line away from the keys, so it can be dragged off a key it is on
	const float  radius      = 5.0f;
	const ImVec2 mouse       = ImGui::GetIO().MousePos;
	const float  mouseX      = mouse.x;
	const float  rulerBottom = origin.y + ImGui::GetFontSize() + 2.0f;
	const float  timeX       = xOf( m_AnimationTime * asset.frameRate );
	if( ImGui::IsItemActivated() )
	{
		m_bDraggingKey        = false;
		const bool bOnRuler   = mouse.y <= rulerBottom;
		const bool bOnKeyRow  = fabsf( mouse.y - middleY ) <= radius + 2.0f;
		const bool bOnTime    = fabsf( mouseX - timeX ) <= 4.0f && !bOnKeyRow;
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
			m_AnimationTime = static_cast<double>( m_DragFrame ) / asset.frameRate;
		}
	}
	if( ImGui::IsItemDeactivated() && m_bDraggingKey )
	{
		m_bDraggingKey   = false;
		const i64 from   = m_DraggedKeyTime;
		const i64 to     = clip.start + std::llround( static_cast<double>( m_DragFrame ) * perFrame );
		ApplyEdit( "Move Keys", [clipIndex, keyNode, from, to]( ModelAsset& edited ) { return ModelOperations::MoveKeys( edited, clipIndex, keyNode, from, to ); } );
		m_AnimationTime = static_cast<double>( m_DragFrame ) / asset.frameRate;
	}

	ImDrawList* drawList = ImGui::GetWindowDrawList();
	drawList->AddRectFilled( origin, ImVec2( origin.x + size.x, origin.y + size.y ), ImGui::GetColorU32( ImGuiCol_FrameBg ) );

	// Note: A numbered line every few frames, as many as fit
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

	// Note: Each key a diamond, the ones on the current frame in the selection's blue, a dragged one where it would land
	const i64 now     = GetCurrentKeyTime();
	auto      drawKey = [&]( float x, ImU32 colour ) {
		drawList->AddQuadFilled( ImVec2( x, middleY - radius ), ImVec2( x + radius, middleY ), ImVec2( x, middleY + radius ), ImVec2( x - radius, middleY ), colour );
	};
	for( const i64 time : times )
	{
		const bool bDragged = m_bDraggingKey && time == m_DraggedKeyTime && ImGui::IsItemActive();
		drawKey( xOf( frameOf( time ) ), bDragged ? ImGui::GetColorU32( ImGuiCol_TextDisabled ) : ( time == now ? ImGui::GetColorU32( kColorAccentBright ) : IM_COL32( 230, 230, 230, 255 ) ) );
	}
	if( m_bDraggingKey && ImGui::IsItemActive() )
	{
		drawKey( xOf( m_DragFrame ), ImGui::GetColorU32( kColorAccentBright ) );
	}

	DrawTimeHandle( origin.y, origin.y + size.y, timeX );
}

void ModelEditor::DrawTimeHandle( float top, float bottom, float x ) const
{
	// Note: The line, and on the frame numbers a box with the current frame, which can be grabbed
	ImDrawList*       drawList = ImGui::GetWindowDrawList();
	const std::string frame    = std::to_string( GetCurrentFrame() );
	const ImVec2      textSize = ImGui::CalcTextSize( frame.c_str() );
	const ImVec2      boxMin( x - textSize.x * 0.5f - 4.0f, top );
	const ImVec2      boxMax( x + textSize.x * 0.5f + 4.0f, top + textSize.y + 2.0f );
	drawList->AddLine( ImVec2( x, top ), ImVec2( x, bottom ), ImGui::GetColorU32( kColorAccentBright ), 2.0f );
	drawList->AddRectFilled( boxMin, boxMax, ImGui::GetColorU32( kColorAccentBright ), 2.0f );
	drawList->AddText( ImVec2( boxMin.x + 4.0f, top + 1.0f ), ImGui::GetColorU32( ImGuiCol_Text ), frame.c_str() );
}

void ModelEditor::EditSelectedCurve( const char* label, bool bLive, const std::function<bool( AnimationCurve& )>& edit )
{
	const CurveRef ref       = m_SelectedCurve;
	const u64      clipIndex = static_cast<u64>( m_AnimationClip );
	auto           apply     = [ref, clipIndex, &edit]( ModelAsset& asset ) {
        AnimationCurve* curve = clipIndex < asset.clips.size() ? FindCurve( asset.clips[clipIndex], ref ) : nullptr;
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
	if( m_SelectedNode < 0 || m_SelectedNode >= static_cast<int>( asset.nodes.size() ) )
	{
		ImGui::TextDisabled( "Select a bone or node to see its curves" );
		return;
	}

	// Note: The selection is dropped when its curve or key is gone, or belongs to another node
	const u32             node     = static_cast<u32>( m_SelectedNode );
	const AnimationCurve* selected = FindCurve( *clip, m_SelectedCurve );
	if( selected == nullptr || clip->layers[m_SelectedCurve.layer].channels[m_SelectedCurve.channel].node != node )
	{
		m_SelectedCurve = CurveRef();
		m_SelectedKey   = -1;
	}
	else if( m_SelectedKey >= static_cast<int>( selected->keys.size() ) )
	{
		m_SelectedKey = -1;
	}

	// Note: The list and the key on the left, the graph filling the rest
	const float listWidth = ImGui::GetFontSize() * 16.0f;
	if( ImGui::BeginChild( "##CurveList", ImVec2( listWidth, 0.0f ), ImGuiChildFlags_Borders ) )
	{
		DrawCurveList( *clip, node );
		DrawSelectedKeyTools( *clip );
	}
	ImGui::EndChild();
	ImGui::SameLine();
	if( ImGui::BeginChild( "##CurveGraph", ImVec2( 0.0f, 0.0f ), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse ) )
	{
		DrawCurveGraph( *clip, node );
	}
	ImGui::EndChild();
}

void ModelEditor::DrawCurveList( const AnimationClip& clip, u32 node )
{
	// Note: Each curve of the node, a box to show it and its name to select it
	bool bAny = false;
	for( int layer = 0; layer < static_cast<int>( clip.layers.size() ); ++layer )
	{
		const std::vector<AnimationChannel>& channels = clip.layers[layer].channels;
		for( int channel = 0; channel < static_cast<int>( channels.size() ); ++channel )
		{
			const int property = GetCurvePropertyIndex( channels[channel].property );
			if( channels[channel].node != node || property < 0 )
				continue;

			bAny = true;
			ImGui::TextDisabled( "%s", kCurvePropertyLabels[property] );
			for( int axis = 0; axis < 3; ++axis )
			{
				const std::optional<AnimationCurve>& curve = channels[channel].curves[axis];
				if( !curve.has_value() )
					continue;

				const CurveRef ref{ layer, channel, axis };
				ImGui::PushID( layer * 100000 + channel * 3 + axis );
				ImGui::Checkbox( "##Show", &m_ShowCurves[property][axis] );
				ShowTooltip( "Shows the curve in the graph" );
				ImGui::SameLine();
				ImGui::PushStyleColor( ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4( GetAxisColour( axis, true ) ) );
				const std::string label = std::string( kAxisLabels[axis] ) + "  " + std::to_string( curve->keys.size() ) + " keys";
				if( ImGui::Selectable( label.c_str(), ref == m_SelectedCurve ) )
				{
					m_SelectedCurve                 = ref;
					m_SelectedKey                   = -1;
					m_ShowCurves[property][axis]    = true;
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
	const AnimationCurve* curve = FindCurve( clip, m_SelectedCurve );
	if( curve == nullptr )
		return;

	ImGui::SeparatorText( "Key" );
	const double perFrame = GetTicksPerFrame();
	if( ImGui::Button( "Insert Key" ) )
	{
		const i64 time  = GetCurrentKeyTime();
		u64       added = 0;
		EditSelectedCurve( "Insert Key", false, [time, &added]( AnimationCurve& edited ) {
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
		EditSelectedCurve( "Delete Key", false, [index]( AnimationCurve& edited ) {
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
	const u64           index = static_cast<u64>( m_SelectedKey );
	const AnimationKey& key   = curve->keys[index];
	int                 frame = static_cast<int>( std::lround( static_cast<double>( key.time - clip.start ) / perFrame ) );
	float               value = key.value;
	Inspector::PropertyLabel( "Frame" );
	if( ImGui::InputInt( "##Frame", &frame ) )
	{
		const i64 time = clip.start + std::llround( static_cast<double>( frame ) * perFrame );
		EditSelectedCurve( "Move Key", true, [index, time]( AnimationCurve& edited ) { return edited.MoveKey( index, time, edited.keys[index].value ); } );
	}
	ShowTooltip( "Moves the key to another frame, between the keys either side" );
	Inspector::PropertyLabel( "Value" );
	if( ImGui::DragFloat( "##Value", &value, 0.01f ) )
	{
		EditSelectedCurve( "Set Key Value", true, [index, value]( AnimationCurve& edited ) { return edited.MoveKey( index, edited.keys[index].time, value ); } );
	}

	// Note: How the curve leaves the key
	static const char* kInterpolations[3] = { "Constant", "Linear", "Cubic" };
	static const i32   kFlags[3]          = { AnimationKey::kConstant, AnimationKey::kLinear, AnimationKey::kCubic };
	const i32          interpolation      = curve->GetInterpolation( index );
	const int          current            = interpolation == AnimationKey::kConstant ? 0 : ( interpolation == AnimationKey::kLinear ? 1 : 2 );
	Inspector::PropertyLabel( "Leaves" );
	if( ImGui::BeginCombo( "##Leaves", kInterpolations[current] ) )
	{
		for( int i = 0; i < 3; ++i )
		{
			if( ImGui::Selectable( kInterpolations[i], i == current ) && i != current )
			{
				const i32 flags = kFlags[i];
				EditSelectedCurve( "Set Interpolation", false, [index, flags]( AnimationCurve& edited ) {
					edited.SetInterpolation( index, flags );
					return true;
				} );
			}
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "How the curve goes on to the next key: holding the value, in a straight line, or a smooth curve following the slopes" );

	// Note: The slopes the curve arrives and leaves with, in value per second, together unless broken
	const bool bUser   = ( key.flags & AnimationKey::kTangentUser ) != 0;
	const bool bBroken = ( key.flags & AnimationKey::kTangentBreak ) != 0;
	ImGui::TextDisabled( bUser ? "Its own slopes" : "Slopes worked out from the keys around" );
	float arriving = static_cast<float>( curve->GetArrivingSlope( index ) );
	float leaving  = static_cast<float>( curve->GetLeavingSlope( index ) );
	Inspector::PropertyLabel( "In" );
	bool  bSlopes  = ImGui::DragFloat( "##In", &arriving, 0.05f );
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
		EditSelectedCurve( "Set Slopes", true, [index, arriving, leaving]( AnimationCurve& edited ) {
			edited.SetSlopes( index, arriving, leaving );
			return true;
		} );
	}

	bool bBreak = bBroken;
	Inspector::PropertyLabel( "Broken" );
	if( ImGui::Checkbox( "##Broken", &bBreak ) )
	{
		EditSelectedCurve( bBreak ? "Break Slopes" : "Join Slopes", false, [index, bBreak]( AnimationCurve& edited ) {
			edited.keys[index].flags = bBreak ? edited.keys[index].flags | AnimationKey::kTangentBreak : edited.keys[index].flags & ~AnimationKey::kTangentBreak;
			return true;
		} );
	}
	ShowTooltip( "Lets the slopes in and out differ, so the curve can turn a corner at the key" );
	ImGui::SameLine();
	ImGui::BeginDisabled( !bUser );
	if( ImGui::Button( "Auto" ) )
	{
		EditSelectedCurve( "Auto Slopes", false, [index]( AnimationCurve& edited ) {
			edited.SetAutoSlopes( index );
			return true;
		} );
	}
	ImGui::EndDisabled();
	ShowTooltip( "Goes back to slopes worked out from the keys around" );
}

void ModelEditor::DrawCurveGraph( const AnimationClip& clip, u32 node )
{
	const ModelAsset& asset    = m_Model.GetAsset();
	const double      perFrame = GetTicksPerFrame();
	const int         endFrame = Max( 1, static_cast<int>( std::lround( static_cast<double>( clip.stop - clip.start ) / perFrame ) ) );

	// Note: The curves shown, the selected one last so it is drawn on top
	std::vector<std::pair<CurveRef, const AnimationCurve*>> shown;
	for( int layer = 0; layer < static_cast<int>( clip.layers.size() ); ++layer )
	{
		for( int channel = 0; channel < static_cast<int>( clip.layers[layer].channels.size() ); ++channel )
		{
			const AnimationChannel& animated = clip.layers[layer].channels[channel];
			const int               property = GetCurvePropertyIndex( animated.property );
			for( int axis = 0; property >= 0 && animated.node == node && axis < 3; ++axis )
			{
				const CurveRef ref{ layer, channel, axis };
				if( animated.curves[axis].has_value() && m_ShowCurves[property][axis] && !( ref == m_SelectedCurve ) )
				{
					shown.push_back( { ref, &*animated.curves[axis] } );
				}
			}
		}
	}
	if( const AnimationCurve* selected = FindCurve( clip, m_SelectedCurve ) )
	{
		shown.push_back( { m_SelectedCurve, selected } );
	}

	auto tickOf = [&]( double frame ) { return clip.start + std::llround( frame * perFrame ); };

	// Note: The values the curves reach, and a tenth more either way, kept still while something is dragged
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
			for( const AnimationKey& key : curve->keys )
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

	// Note: Values down the left, frames along the top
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
	auto        frameOfKey = [&]( const AnimationKey& key ) { return static_cast<double>( key.time - clip.start ) / perFrame; };

	// Note: How far a slope handle reaches, and where it is for a slope in value per second
	const float pixelsPerSecond = ( right - left ) / static_cast<float>( endFrame / asset.frameRate );
	const float pixelsPerValue  = ( bottom - top ) / range;
	auto        handleOf        = [&]( const ImVec2& at, double slope, float side ) {
        const ImVec2 along( pixelsPerSecond, -static_cast<float>( slope ) * pixelsPerValue );
        const float  length = sqrtf( along.x * along.x + along.y * along.y );
        return ImVec2( at.x + side * along.x / length * 40.0f, at.y + side * along.y / length * 40.0f );
	};

	const AnimationCurve* selected = FindCurve( clip, m_SelectedCurve );
	const bool            bKey     = selected != nullptr && m_SelectedKey >= 0;
	const AnimationKey*   key      = bKey ? &selected->keys[m_SelectedKey] : nullptr;
	const ImVec2          keyAt    = bKey ? ImVec2( xOf( frameOfKey( *key ) ), yOf( key->value ) ) : ImVec2();
	const bool            bArriving = bKey && m_SelectedKey > 0 && selected->GetInterpolation( m_SelectedKey - 1 ) == AnimationKey::kCubic;
	const bool            bLeaving  = bKey && m_SelectedKey + 1 < static_cast<int>( selected->keys.size() ) && selected->GetInterpolation( m_SelectedKey ) == AnimationKey::kCubic;
	const ImVec2          arrivingAt = bArriving ? handleOf( keyAt, selected->GetArrivingSlope( m_SelectedKey ), -1.0f ) : ImVec2();
	const ImVec2          leavingAt  = bLeaving ? handleOf( keyAt, selected->GetLeavingSlope( m_SelectedKey ), 1.0f ) : ImVec2();

	// Note: A press on a handle sets its slope, on a key selects and moves it, anywhere else picks the frame. The frame
	// numbers along the top always pick the frame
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
			m_AnimationTime = static_cast<double>( frame ) / asset.frameRate;
		}
		else if( m_CurveDrag == CurveDrag::Key && m_SelectedKey >= 0 )
		{
			const u64   index = static_cast<u64>( m_SelectedKey );
			const i64   time  = tickOf( frame );
			const float value = valueAt( mouse.y );
			EditSelectedCurve( "Move Key", true, [index, time, value]( AnimationCurve& edited ) { return edited.MoveKey( index, time, value ); } );
			m_AnimationTime = static_cast<double>( frame ) / asset.frameRate;
		}
		else if( ( m_CurveDrag == CurveDrag::ArrivingHandle || m_CurveDrag == CurveDrag::LeavingHandle ) && bKey )
		{
			// Note: The handle stays on its own side of the key
			const bool  bArrivingSide = m_CurveDrag == CurveDrag::ArrivingHandle;
			const float across        = bArrivingSide ? Min( mouse.x - keyAt.x, -1.0f ) : Max( mouse.x - keyAt.x, 1.0f );
			const float slope         = ( keyAt.y - mouse.y ) / pixelsPerValue / ( across / pixelsPerSecond );
			const bool  bBroken       = ( key->flags & AnimationKey::kTangentBreak ) != 0;
			const float arriving      = bArrivingSide || !bBroken ? slope : static_cast<float>( selected->GetArrivingSlope( m_SelectedKey ) );
			const float leaving       = !bArrivingSide || !bBroken ? slope : static_cast<float>( selected->GetLeavingSlope( m_SelectedKey ) );
			const u64   index         = static_cast<u64>( m_SelectedKey );
			EditSelectedCurve( "Set Slopes", true, [index, arriving, leaving]( AnimationCurve& edited ) {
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

	// Note: A numbered line every few frames, and five across for values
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
		const float value = m_CurveRangeMin + range * static_cast<float>( line ) / 4.0f;
		char        label[32] = {};
		std::snprintf( label, sizeof( label ), "%.3g", value );
		drawList->AddLine( ImVec2( left, yOf( value ) ), ImVec2( right, yOf( value ) ), ImGui::GetColorU32( ImGuiCol_Border ) );
		drawList->AddText( ImVec2( origin.x + 4.0f, yOf( value ) - ImGui::GetFontSize() * 0.5f ), ImGui::GetColorU32( ImGuiCol_TextDisabled ), label );
	}

	// Note: Each curve sampled every few pixels, its keys as squares, the selected key filled
	for( const auto& [ref, curve] : shown )
	{
		const bool         bSelected = ref == m_SelectedCurve;
		std::vector<ImVec2> points;
		for( float x = left; x <= right; x += 3.0f )
		{
			points.push_back( ImVec2( x, yOf( curve->Sample( tickOf( frameAt( x ) ) ) ) ) );
		}
		drawList->AddPolyline( points.data(), static_cast<int>( points.size() ), GetAxisColour( ref.axis, bSelected ), ImDrawFlags_None, bSelected ? 2.0f : 1.0f );
		for( u64 i = 0; i < curve->keys.size(); ++i )
		{
			const ImVec2 at( xOf( frameOfKey( curve->keys[i] ) ), yOf( curve->keys[i].value ) );
			const bool   bThisKey = bSelected && static_cast<int>( i ) == m_SelectedKey;
			drawList->AddRectFilled( ImVec2( at.x - 3.0f, at.y - 3.0f ), ImVec2( at.x + 3.0f, at.y + 3.0f ), bThisKey ? ImGui::GetColorU32( kColorAccentBright ) : GetAxisColour( ref.axis, bSelected ) );
		}
	}

	// Note: The selected key's slope handles, lines out to a dot
	for( const auto& [bShow, at] : { std::pair<bool, ImVec2>{ bArriving, arrivingAt }, std::pair<bool, ImVec2>{ bLeaving, leavingAt } } )
	{
		if( !bShow )
			continue;
		drawList->AddLine( keyAt, at, ImGui::GetColorU32( kColorAccentBright ) );
		drawList->AddCircleFilled( at, 4.0f, ImGui::GetColorU32( kColorAccentBright ) );
	}

	DrawTimeHandle( origin.y, bottom, xOf( m_AnimationTime * asset.frameRate ) );
	drawList->PopClipRect();
}

void ModelEditor::UpdateAnimation()
{
	// Note: An edit can drop the clip shown
	if( m_AnimationClip >= static_cast<int>( m_Model.GetAsset().clips.size() ) )
	{
		m_AnimationClip   = -1;
		m_bAnimationPlays = false;
	}

	const ModelSkeleton& skeleton = m_Model.GetDrawData().skeleton;
	const AnimationClip* clip     = GetShownClip();
	if( clip == nullptr || skeleton.IsEmpty() || static_cast<u64>( m_AnimationClip ) >= skeleton.clips.size() )
	{
		m_PoseMatrices.clear();
		m_PosePalette.clear();
	}
	else
	{
		const double length = clip->GetLength();
		if( m_bAnimationPlays )
		{
			m_AnimationTime += static_cast<double>( App::GetFrameTime() );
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

		// Note: The draw data's clips are the asset's, copied when it was built
		skeleton.EvaluateNodes( &skeleton.clips[m_AnimationClip], m_AnimationTime, m_PoseMatrices );
		skeleton.BuildPalette( m_PoseMatrices, m_PosePalette );
	}

	if( Entity* modelEntity = FindPreviewEntity( m_ModelId ) )
	{
		if( PreviewModelComponent* preview = modelEntity->GetComponent<PreviewModelComponent>() )
		{
			preview->SetPose( m_PosePalette );
		}
	}
}

const AnimationClip* ModelEditor::GetShownClip() const
{
	const ModelAsset& asset = m_Model.GetAsset();
	return m_AnimationClip >= 0 && m_AnimationClip < static_cast<int>( asset.clips.size() ) ? &asset.clips[m_AnimationClip] : nullptr;
}

Matrix44 ModelEditor::GetPosedModelMatrix( u32 nodeIndex ) const
{
	if( nodeIndex < m_PoseMatrices.size() )
		return m_PoseMatrices[nodeIndex];

	// Note: At rest a skinned model is drawn as it was bound, so its bones are shown where they were bound too
	const ModelAsset& asset = m_Model.GetAsset();
	if( nodeIndex < asset.nodes.size() && asset.nodes[nodeIndex].bindPose.has_value() )
		return asset.fileToModel * *asset.nodes[nodeIndex].bindPose;

	return asset.GetModelMatrix( nodeIndex );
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

		// Note: Counted as Blender does: vertices are the shared positions and faces the polygons, the GPU draws more
		// vertices where corners differ in normal or UV
		const ModelAsset& asset         = m_Model.GetAsset();
		u64               positionCount = 0;
		u64               polygonCount  = 0;
		for( const PolygonMesh& geometry : asset.geometries )
		{
			positionCount += geometry.positions.size();
			polygonCount += geometry.polygons.size();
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
		             size.x, size.y, size.z );
	}
	ImGui::End();
}

void ModelEditor::DrawImportPopup()
{
	if( m_bImportRequested )
	{
		m_bImportRequested = false;
		ImGui::OpenPopup( kImportPopup );
	}

	if( ImGui::BeginPopupModal( kImportPopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		if( ImGui::IsWindowAppearing() )
		{
			ImGui::SetKeyboardFocusHere();
		}

		ImGui::TextDisabled( "Full path of an .obj or .fbx file" );
		ImGui::SetNextItemWidth( 600.0f * GetDisplayScale() );
		const bool bConfirmed = ImGui::InputText( "##Path", m_ImportPath, sizeof( m_ImportPath ), ImGuiInputTextFlags_EnterReturnsTrue );

		ImGui::BeginDisabled( m_ImportPath[0] == '\0' );
		const bool bImportPressed = ImGui::Button( "Import" );
		ImGui::EndDisabled();

		ImGui::SameLine();
		if( ImGui::Button( "Cancel" ) )
		{
			ImGui::CloseCurrentPopup();
		}

		if( ( bConfirmed || bImportPressed ) && m_ImportPath[0] != '\0' )
		{
			ImportModel( m_ImportPath );
			ImGui::CloseCurrentPopup();
		}

		ImGui::EndPopup();
	}
}

void ModelEditor::DrawSaveAsPopup()
{
	if( m_bSaveAsRequested )
	{
		m_bSaveAsRequested = false;

		// Note: Starts from the model's own file, so saving a copy beside it is a small change
		std::strncpy( m_SaveAsPath, m_Model.GetSourcePath().c_str(), sizeof( m_SaveAsPath ) - 1 );
		m_SaveAsPath[sizeof( m_SaveAsPath ) - 1] = '\0';
		ImGui::OpenPopup( kSaveAsPopup );
	}

	if( ImGui::BeginPopupModal( kSaveAsPopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		if( ImGui::IsWindowAppearing() )
		{
			ImGui::SetKeyboardFocusHere();
		}

		ImGui::TextDisabled( "Full path of the .obj file to write" );
		ImGui::SetNextItemWidth( 600.0f * GetDisplayScale() );
		const bool bConfirmed = ImGui::InputText( "##Path", m_SaveAsPath, sizeof( m_SaveAsPath ), ImGuiInputTextFlags_EnterReturnsTrue );

		// Note: Saving over a file replaces it, which undo can't bring back
		std::error_code ec;
		if( m_SaveAsPath[0] != '\0' && std::filesystem::exists( m_SaveAsPath, ec ) )
		{
			ImGui::TextColored( kColorAccentBright, "A file is already there, saving replaces it" );
		}

		ImGui::BeginDisabled( m_SaveAsPath[0] == '\0' );
		const bool bSavePressed = ImGui::Button( "Save" );
		ImGui::EndDisabled();

		ImGui::SameLine();
		if( ImGui::Button( "Cancel" ) )
		{
			ImGui::CloseCurrentPopup();
		}

		if( ( bConfirmed || bSavePressed ) && m_SaveAsPath[0] != '\0' )
		{
			m_Model.SaveAs( m_SaveAsPath );
			ImGui::CloseCurrentPopup();
		}

		ImGui::EndPopup();
	}
}
