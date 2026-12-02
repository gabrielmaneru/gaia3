#include "modelEditor.h"

#include "components/previewModelComponent.h"
#include "modelOperations.h"

#include <components/cameraComponent.h>
#include <components/lightComponent.h>
#include <components/modelComponent.h>
#include <core/app.h>
#include <core/log.h>
#include <core/time.h>
#include <editor/debugDraw.h>
#include <editor/editorStyle.h>
#include <editor/inspector.h>
#include <gfx/color.h>
#include <gfx/material.h>
#include <gfx/model.h>
#include <gfx/model/utils/objFile.h>
#include <gfx/shader.h>
#include <gfx/texture.h>
#include <math/mathHelpers.h>
#include <math/matrix.h>
#include <math/quaternionTransforms.h>
#include <math/utils/box.h>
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
constexpr const char* kAssetWindow      = "Asset";
constexpr const char* kTimelineWindow   = "Timeline";

constexpr const char* kGroundModel = "plane";

// Note: From high up and to one side, so shapes read well
const Vec3 kSunDirection = Vec3( -0.4f, -0.8f, -0.6f ).Normalized();

// Note: Of one sub-mesh when subMeshIndex is not -1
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

ImU32 GetAxisColour( int axis, bool bSelected )
{
	const ImVec4 colour = axis == 0 ? kColorAxisX : ( axis == 1 ? kColorAxisY : kColorAxisZ );
	return ImGui::ColorConvertFloat4ToU32( WithAlpha( colour, bSelected ? 1.0f : 150.0f / 255.0f ) );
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

	m_SelectedBone    = -1;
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
	m_SelectedBone    = -1;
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

	if( FreeCameraComponent* free = camera->GetComponent<FreeCameraComponent>() )
	{
		m_OrbitDistance = OrbitCameraComponent::GetFramingDistance( boundingVolume, free->GetHorizontalFOV() );
		camera->SetPosition( boundingVolume.GetCenter() - camera->GetRotation().Rotate( Vec3::V_Front ) * Scalar( m_OrbitDistance ) );
		FitFreeCamera( *free );
	}
}

void ModelEditor::FitFreeCamera( FreeCameraComponent& free ) const
{
	// Note: A model in centimetres is resized in the Asset tab rather than changing the speed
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

bool ModelEditor::ApplyGeometryEdit( std::string_view label, int bone, const std::function<bool( PolygonMesh& )>& edit )
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	if( meshIndex < 0 )
		return false;

	return ApplyEdit( label, [meshIndex, &edit]( ModelAsset& asset ) { return edit( asset.meshes[meshIndex].geometry ); } );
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
	// Note: A mesh's geometry is drawn at its bone's place
	const Matrix44 pending = GetPendingTransform().ToMatrix44();
	return m_SelectedBone >= 0 ? pending * m_Model.GetAsset().GetBoneMatrix( static_cast<u32>( m_SelectedBone ) ) : pending;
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

	if( m_SelectedVertex != PolygonVertex::kNoIndex )
		return { m_SelectedVertex };

	if( m_bEdgeSelected )
		return { m_SelectedEdge.a, m_SelectedEdge.b };

	if( m_SelectedFace != PolygonVertex::kNoIndex )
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

	// Note: While a clip is shown it moves only to set keys
	if( m_SelectedBone >= 0 && GetSelectedGeometry() == nullptr )
	{
		if( GetShownClip() != nullptr && !m_bAutoKey )
			return false;

		const Matrix44 world = GetPendingTransform().ToMatrix44() * GetPosedObjectMatrix( static_cast<u32>( m_SelectedBone ) );
		outTransform         = Transform( Vec3( world.col[3] ), Transform::FromMatrix44( world ).rotation, Vec3::V_One );
		return true;
	}

	const std::vector<u32> positions = GetSelectedPositions();
	if( positions.empty() )
	{
		outTransform = GetPendingTransform();
		return true;
	}

	const Vec3 centre = Vec3( GetSelectedBoneMatrix() * Vec4( ModelSelection::GetCentre( *GetSelectedGeometry(), positions ), 1.0f ) );
	outTransform      = Transform( centre, Quat(), Vec3::V_One );
	return true;
}

void ModelEditor::SetGizmoTarget( const Transform& transform )
{
	if( m_SelectedBone >= 0 && GetSelectedGeometry() == nullptr )
	{
		if( !m_Model.IsLiveEditing() )
		{
			GetGizmoTarget( m_SelectionDrag.start );
			m_SelectionDrag.startBoneMatrix = GetPosedObjectMatrix( static_cast<u32>( m_SelectedBone ) );
		}

		const Transform& start   = m_SelectionDrag.start;
		const char*      verb    = !IsSameRotation( transform.rotation, start.rotation ) ? "Rotate" : !( transform.scale == start.scale ) ? "Scale"
		                                                                                                                                  : "Move";
		const Matrix44   pending = GetPendingTransform().ToMatrix44();
		const Matrix44   world   = transform.ToMatrix44() * start.ToMatrix44().Inverse() * pending * m_SelectionDrag.startBoneMatrix;
		MoveSelectedBone( pending.Inverse() * world, verb );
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

		// Note: A bone squashed flat has no space of its own to move its vertices in
		if( !GetSelectedBoneMatrix().IsInvertible() )
			return;

		// Note: Every frame moves the vertices from where they started
		const PolygonMesh& mesh = *GetSelectedGeometry();
		GetGizmoTarget( m_SelectionDrag.start );
		m_SelectionDrag.positions = positions;
		m_SelectionDrag.polygons  = ModelSelection::GetPolygonsAtPositions( mesh, positions );
		m_SelectionDrag.startPositions.clear();
		for( const u32 position : positions )
		{
			m_SelectionDrag.startPositions.push_back( mesh.positions[position] );
		}

		// Note: Named after what the first change did, like "Rotate Face"
		const Transform& start = m_SelectionDrag.start;
		const char*      verb  = !IsSameRotation( transform.rotation, start.rotation ) ? "Rotate" : !( transform.scale == start.scale ) ? "Scale"
		                                                                                                                                : "Move";
		m_Model.BeginLiveEdit( std::string( verb ) + " " + ModelSelection::GetModeName( m_SelectionMode ) );
	}

	m_SelectionDrag.current = transform;

	// Note: In the selected bone's own space, where its mesh is
	const Matrix44 move      = ModelSelection::GetLocalMove( m_SelectionDrag.start.ToMatrix44(), transform.ToMatrix44(), GetSelectedBoneMatrix() );
	const float    angle     = m_AutoSmoothAngle;
	const int      meshIndex = m_Model.GetBoneMesh( m_SelectedBone );
	m_Model.UpdateLiveEdit( [this, &move, angle, meshIndex]( ModelAsset& asset ) {
		PolygonMesh& mesh = asset.meshes[meshIndex].geometry;
		for( u64 i = 0; i < m_SelectionDrag.positions.size(); ++i )
		{
			mesh.positions[m_SelectionDrag.positions[i]] = Vec3( move * Vec4( m_SelectionDrag.startPositions[i], 1.0f ) );
		}

		// Note: Smoothed again as they move, like Blender's Auto Smooth
		ModelOperations::AutoSmooth( mesh, angle, m_SelectionDrag.polygons );
	} );
}

void ModelEditor::MoveSelectedBone( const Matrix44& modelMatrix, const char* verb )
{
	const u32  bone = static_cast<u32>( m_SelectedBone );
	const bool bKey = GetShownClip() != nullptr;
	if( !m_Model.IsLiveEditing() )
	{
		const bool bJoint = m_Model.GetAsset().bones[bone].bJoint;
		m_Model.BeginLiveEdit( std::string( verb ) + ( bJoint ? " Bone" : " Group" ) + ( bKey ? ", Auto Key" : "" ) );
	}

	const Matrix44 world    = GetPendingTransform().ToMatrix44() * modelMatrix;
	m_SelectionDrag.current = Transform( Vec3( world.col[3] ), Transform::FromMatrix44( world ).rotation, Vec3::V_One );

	if( !bKey )
	{
		m_Model.UpdateLiveEdit( [bone, &modelMatrix]( ModelAsset& asset ) { ModelOperations::SetBoneModelMatrix( asset, bone, modelMatrix ); } );
		return;
	}

	m_bAnimationPlays            = false;
	m_AnimationTime              = static_cast<double>( GetCurrentFrame() ) / m_Model.GetAsset().animationLib.frameRate;
	const ModelAsset& asset      = m_Model.GetAsset();
	const u32         parent     = asset.skeleton.bones[bone].parent;
	const Matrix44    parentPose = parent < asset.GetBoneCount() ? GetPosedObjectMatrix( parent ) : asset.skeleton.rootMatrix;
	if( !parentPose.IsInvertible() )
		return;

	const ::Transform local     = Transform::FromMatrix44( parentPose.Inverse() * modelMatrix );
	const u64         clipIndex = static_cast<u64>( m_AnimationClip );
	const i64         time      = GetCurrentKeyTime();
	m_Model.UpdateLiveEdit( [clipIndex, bone, time, &local]( ModelAsset& edited ) { ModelOperations::KeyBoneTransform( edited, clipIndex, bone, time, local ); } );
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
	// Note: Without a model, a unit box, so the scene still shows a ground
	AABB placed = GetShownBoundingVolume();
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
	// Note: A scale of 0 squashes the model flat and can't be undone, so it is refused
	if( !transform.IsInvertible() )
		return;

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

	const Matrix44 matrix = GetPendingTransform().ToMatrix44();
	Vec3           vertices[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( boundingVolume.min, boundingVolume.max, vertices );

	AABB shown;
	for( const Vec3& vertex : vertices )
	{
		shown.Add( Vec3( matrix * Vec4( vertex, 1.0f ) ) );
	}
	return shown;
}

void ModelEditor::ClampSelection()
{
	if( m_SelectedBone >= static_cast<int>( m_Model.GetAsset().GetBoneCount() ) )
	{
		m_SelectedBone    = -1;
		m_SelectedSubMesh = -1;
		return;
	}

	const MeshData* drawMesh = GetDrawMesh( m_SelectedBone );
	if( m_SelectedSubMesh >= ( drawMesh != nullptr ? static_cast<int>( drawMesh->subMeshes.size() ) : 0 ) )
	{
		m_SelectedSubMesh = -1;
	}

	// Note: Edits that keep the vertices and faces where they are keep the selection
	const PolygonMesh* geometry = GetSelectedGeometry();
	if( geometry == nullptr )
	{
		ClearElementSelection();
		return;
	}

	const PolygonMesh& mesh = *geometry;
	if( m_SelectedVertex != PolygonVertex::kNoIndex && m_SelectedVertex >= mesh.positions.size() )
	{
		m_SelectedVertex = PolygonVertex::kNoIndex;
	}
	if( m_SelectedFace != PolygonVertex::kNoIndex && m_SelectedFace >= mesh.polygons.size() )
	{
		m_SelectedFace = PolygonVertex::kNoIndex;
	}
	if( m_bEdgeSelected && m_SelectedEdge.b >= mesh.positions.size() )
	{
		m_bEdgeSelected = false;
	}
}

void ModelEditor::ClearElementSelection()
{
	m_SelectedVertex = PolygonVertex::kNoIndex;
	m_SelectedFace   = PolygonVertex::kNoIndex;
	m_bEdgeSelected  = false;
}

bool ModelEditor::HasElementSelection() const
{
	return m_SelectedVertex != PolygonVertex::kNoIndex || m_SelectedFace != PolygonVertex::kNoIndex || m_bEdgeSelected;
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
		projection.modelViewProjection = camera->GetProjectionMatrix( projection.size ) * camera->GetViewMatrix() * GetSelectedBoneMatrix();
	}
	return projection;
}

void ModelEditor::OnViewportPicked( const PickResult& result, Vec2 pixel )
{
	ClearElementSelection();

	// Note: A click on the ground or the sky clears the selection
	const Entity*                modelEntity = FindPreviewEntity( m_ModelId );
	const PreviewModelComponent* preview     = modelEntity != nullptr ? modelEntity->GetComponent<PreviewModelComponent>() : nullptr;
	const ModelAsset::Lookups&   lookups     = m_Model.GetLookups();
	if( preview == nullptr || result.renderable != static_cast<const Renderable*>( preview ) || result.triangle >= lookups.triangleToPolygon.size() )
	{
		m_SelectedBone    = -1;
		m_SelectedSubMesh = -1;
		return;
	}

	// Note: The vertex and edge are found in the bone's own space
	m_SelectedBone             = static_cast<int>( m_Model.GetAsset().meshes[lookups.triangleToMesh[result.triangle]].bone );
	const PolygonMesh& mesh    = *GetSelectedGeometry();
	const u32          polygon = lookups.triangleToPolygon[result.triangle];
	m_SelectedSubMesh          = m_SelectionMode == SelectionMode::Mesh ? -1 : static_cast<int>( ModelSelection::GetSubMeshIndex( mesh, polygon ) );
	m_BoneNameIndex            = -1;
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

		if( ImGui::MenuItem( "Save", "Ctrl+S", false, !m_Model.IsEmpty() && !m_Model.GetSourcePath().empty() ) )
		{
			m_Model.Save();
		}
		ShowTooltip( "Writes the model back to the file it came from, .obj or .fbx. An OBJ's materials stay in their .mtl files. An FBX is written whole, with its bones, skins, materials and clips, its pivots and pre-rotations baked into plain transforms" );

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
	// Note: On a see-through background so the model shows around them
	const float margin = 8.0f * GetDisplayScale();
	ImGui::SetCursorScreenPos( ImVec2( position.x + margin, position.y + margin ) );

	ImGui::PushStyleColor( ImGuiCol_FrameBg, WithAlpha( kColorStrip, 0.85f ) );
	ImGui::PushStyleColor( ImGuiCol_FrameBgHovered, WithAlpha( kColorStripHovered, 0.9f ) );
	ImGui::PushStyleColor( ImGuiCol_Button, WithAlpha( kColorStrip, 0.85f ) );
	ImGui::PushStyleColor( ImGuiCol_ButtonHovered, WithAlpha( kColorStripHovered, 0.9f ) );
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

	// Note: A drag becomes one undo step once the gizmo, or a Transform field, is let go
	if( m_Model.IsLiveEditing() && !GetGizmo().IsInUse() && !ImGui::IsAnyItemActive() )
	{
		m_Model.EndLiveEdit();
	}

	// Note: Shortcuts only while no text field is being typed in
	if( ImGui::GetIO().WantTextInput )
		return;

	// Note: Like in Blender and most file browsers
	if( ImGui::IsKeyChordPressed( ImGuiKey_F2 ) && m_SelectedBone >= 0 && !HasElementSelection() )
	{
		RequestRename( m_SelectedBone );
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

	// Note: Like Blender's edit modes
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
	if( m_bDebugDrawMesh && GetSelectedGeometry() != nullptr )
	{
		DrawMeshDebug( GetSelectedBoneMatrix() );
	}

	// Note: The box of the mesh it is in would only hide it
	if( HasElementSelection() )
	{
		DrawElementHighlight( GetSelectedBoneMatrix() );
	}
	else
	{
		debugDraw::DrawBox( GetSelectionBoundingVolume( data, m_Model.GetBoneMesh( m_SelectedBone ), m_SelectedSubMesh ), matrix, ToColor( kColorAccentBright ), false );
	}

	if( m_bShowNormals )
	{
		DrawNormals( matrix );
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
	const float length = sqrtf( along.LengthSq() );
	if( length < 1e-6f )
		return;
	if( m_BoneShape.positions.empty() )
	{
		debugDraw::DrawLine( from, to, edge, false );
		return;
	}

	// Note: The shape's Y runs from joint to joint, scaled by the bone's length
	const Vec3     y      = along * Scalar( 1.0f / length );
	const Vec3     helper = fabsf( y.y ) < 0.99f ? Vec3::V_Up : Vec3( 1.0f, 0.0f, 0.0f );
	const Vec3     x      = Cross( helper, y ).Normalized();
	const Vec3     z      = Cross( x, y );
	const Matrix44 matrix( Vec4( x * Scalar( length ), 0.0f ), Vec4( y * Scalar( length ), 0.0f ), Vec4( z * Scalar( length ), 0.0f ), Vec4( from, 1.0f ) );
	auto           toWorld = [&]( u32 position ) { return Vec3( matrix * Vec4( m_BoneShape.positions[position], 1.0f ) ); };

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
	// Note: A bone with no child bone points on along its parent's bone for half its length
	const ModelAsset& asset = m_Model.GetAsset();
	const u32         count = static_cast<u32>( asset.GetBoneCount() );
	auto              joint = [&]( u32 bone ) { return Vec3( transform * GetPosedObjectMatrix( bone ) * Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) ); };
	for( u32 bone = 0; bone < count; ++bone )
	{
		if( !asset.bones[bone].bJoint )
			continue;

		bool bHasChildBone = false;
		for( u32 child = 0; child < count; ++child )
		{
			if( asset.skeleton.bones[child].parent == bone && asset.bones[child].bJoint )
			{
				DrawBoneShape( joint( bone ), joint( child ), static_cast<int>( bone ) == m_SelectedBone );
				bHasChildBone = true;
			}
		}

		const u32 parent = asset.skeleton.bones[bone].parent;
		if( !bHasChildBone && parent < count && asset.bones[parent].bJoint )
		{
			const Vec3 position = joint( bone );
			DrawBoneShape( position, position + ( position - joint( parent ) ) * Scalar( 0.5f ), static_cast<int>( bone ) == m_SelectedBone );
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
	auto        toWorld = [&]( u32 position ) { return Vec3( transform * Vec4( mesh.positions[position], 1.0f ) ); };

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

void ModelEditor::DrawElementHighlight( const Matrix44& transform )
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	if( geometry == nullptr )
		return;

	const PolygonMesh& mesh    = *geometry;
	const Color        outline = ToColor( kColorAccentBright );
	auto               toWorld = [&]( u32 position ) { return Vec3( transform * Vec4( mesh.positions[position], 1.0f ) ); };

	// Note: Over the model, so the selection shows from any side
	if( m_SelectedFace != PolygonVertex::kNoIndex )
	{
		const Polygon& polygon = mesh.polygons[m_SelectedFace];
		const Color    fill    = outline.WithAlpha( 0.35f );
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

	if( m_bEdgeSelected )
	{
		debugDraw::DrawLine( toWorld( m_SelectedEdge.a ), toWorld( m_SelectedEdge.b ), outline, false );
	}

	if( m_SelectedVertex != PolygonVertex::kNoIndex )
	{
		// Note: Its size a share of the distance, so it looks the same near or far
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

	// Note: A flattening transform has no inverse, nothing is drawn then
	const Matrix33 linear( Vec3( transform.col[0] ), Vec3( transform.col[1] ), Vec3( transform.col[2] ) );
	if( !linear.IsInvertible() )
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

	const Matrix33 inverse = linear.Inverse();
	const Matrix33 normalMatrix( inverse.GetRow( 0 ), inverse.GetRow( 1 ), inverse.GetRow( 2 ) );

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

		const Vec3 worldPosition = Vec3( transform * Vec4( data.positions[i], 1.0f ) );
		const Vec3 worldNormal   = turnedNormal.Normalized();

		// Note: Like the Normals draw mode
		const Color color( worldNormal.x * 0.5f + 0.5f, worldNormal.y * 0.5f + 0.5f, worldNormal.z * 0.5f + 0.5f );
		debugDraw::DrawLine( worldPosition, worldPosition + worldNormal * Scalar( length ), color );
	}
}

bool ModelEditor::RenameBone( int bone, const std::string& name )
{
	if( !ApplyEdit( "Rename", [bone, name]( ModelAsset& asset ) { return ModelOperations::RenameBone( asset, static_cast<u32>( bone ), name ); } ) )
		return false;

	// Note: The Inspector's name field reads the new name
	m_BoneNameIndex = -1;
	return true;
}

bool ModelEditor::DeleteBone( int bone )
{
	const char* label = m_Model.GetBoneMesh( bone ) >= 0 ? "Delete Mesh" : ( m_Model.GetAsset().bones[bone].bJoint ? "Delete Bone" : "Delete Group" );
	if( !ApplyEdit( label, [bone]( ModelAsset& asset ) { return ModelOperations::DeleteBone( asset, static_cast<u32>( bone ) ); } ) )
		return false;

	m_SelectedBone    = -1;
	m_SelectedSubMesh = -1;
	m_BoneNameIndex   = -1;
	ClearElementSelection();
	return true;
}

bool ModelEditor::SetSubMeshMaterial( int bone, int subMeshIndex, const std::string& materialSlot )
{
	if( !ApplyGeometryEdit( "Change Material", bone, [subMeshIndex, materialSlot]( PolygonMesh& mesh ) { return ModelOperations::SetMaterialSlot( mesh, subMeshIndex, materialSlot ); } ) )
		return false;

	// Note: The sub-mesh can join another one using that material, so its mesh stays selected
	m_SelectedBone    = bone;
	m_SelectedSubMesh = -1;
	ClearElementSelection();
	return true;
}

bool ModelEditor::SplitSubMesh( int bone, int subMeshIndex )
{
	const int meshIndex = m_Model.GetBoneMesh( bone );
	u32       added     = ModelAsset::kNoIndex;
	if( meshIndex < 0 || !ApplyEdit( "Split Sub-mesh", [meshIndex, subMeshIndex, &added]( ModelAsset& asset ) {
		    added = ModelOperations::SplitSubMesh( asset, static_cast<u32>( meshIndex ), static_cast<u64>( subMeshIndex ) );
		    return added != ModelAsset::kNoIndex;
	    } ) )
		return false;

	m_SelectedBone     = static_cast<int>( added );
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
	if( ImGui::MenuItem( "Rename...", "F2" ) )
	{
		RequestRename( bone );
	}

	bool bEdited = false;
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
	if( bone == m_SelectedBone && m_SelectedSubMesh < 0 )
	{
		nodeFlags |= ImGuiTreeNodeFlags_Selected;
	}

	const std::string& name     = asset.skeleton.bones[bone].name;
	const bool         bSkinned = meshIndex >= 0 && !asset.meshes[meshIndex].skin.IsEmpty();
	const std::string  details  = meshIndex >= 0 ? std::to_string( GetMeshTriangleCount( mesh ) ) + " tris" + ( bSkinned ? ", skinned" : "" ) : ( asset.bones[bone].bJoint ? "bone" : "" );
	const std::string  rowLabel = ( name.empty() ? std::string( "(unnamed)" ) : name ) + "  " + details;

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

	const bool bOpen = ImGui::TreeNodeEx( reinterpret_cast<void*>( static_cast<intptr_t>( bone ) ), nodeFlags, "%s", rowLabel.c_str() );
	if( bRevealHere )
	{
		ImGui::SetScrollHereY();
		m_bRevealSelection = false;
	}
	if( ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen() )
	{
		m_SelectedBone    = bone;
		m_SelectedSubMesh = -1;
		ClearElementSelection();
	}

	if( ImGui::BeginPopupContextItem() )
	{
		if( ImGui::IsWindowAppearing() )
		{
			m_SelectedBone    = bone;
			m_SelectedSubMesh = -1;
			ClearElementSelection();
		}
		bEdited = DrawBoneContextMenu( bone );
		ImGui::EndPopup();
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
			m_SelectedBone    = bone;
			m_SelectedSubMesh = subMeshIndex;
			ClearElementSelection();
		}

		if( ImGui::BeginPopupContextItem() )
		{
			if( ImGui::IsWindowAppearing() )
			{
				m_SelectedBone    = bone;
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
			ImGui::TextDisabled( "No model, use File > Open or Import" );
		}
		else
		{
			ImGui::Text( "%s%s", m_Model.GetName().c_str(), m_Model.IsModified() ? " *" : "" );
			ImGui::TextDisabled( "%s", m_Model.GetSourcePath().c_str() );
			ImGui::Separator();

			// Note: A bone whose parent is in the other section starts its own tree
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
					m_SelectedBone    = -1;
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
		ImGui::TextDisabled( "Saved as materials/<name>.mtl in the project" );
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
	if( name.empty() || name.find_first_of( " \t" ) != std::string::npos || std::find( taken.begin(), taken.end(), name ) != taken.end() || manager.FindResource<Material>( name ) != nullptr || manager.GetAppPath().empty() )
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
	m_SelectedBone    = bone;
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

	PushGreyHeaders();
	const bool bOpen = ImGui::CollapsingHeader( title, ImGuiTreeNodeFlags_DefaultOpen );
	PopGreyHeaders();
	if( !bOpen )
		return;

	// Note: In the bone's own space, before the pending transform
	if( m_SelectedVertex != PolygonVertex::kNoIndex )
	{
		const Vec3& position = mesh.positions[m_SelectedVertex];
		ImGui::Text( "Vertex %u", m_SelectedVertex );
		ImGui::Text( "Position %.4f, %.4f, %.4f", position.x, position.y, position.z );
		ImGui::Text( "In %u faces", ModelSelection::CountFacesAtVertex( mesh, m_SelectedVertex ) );

		if( !asset.meshes[meshIndex].skin.IsEmpty() && m_SelectedVertex < mesh.weights.size() )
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

	if( m_SelectedFace != PolygonVertex::kNoIndex )
	{
		const Polygon& polygon = mesh.polygons[m_SelectedFace];
		ImGui::Text( "Face %u", m_SelectedFace );
		ImGui::Text( "%u vertices, %u triangles", polygon.vertexCount, polygon.vertexCount - 2 );
		ImGui::Text( "Material %s", GetSlotLabel( polygon.materialSlot ) );
		ImGui::SameLine();
		if( ImGui::SmallButton( "Edit" ) )
		{
			RequestMaterialEdit( polygon.materialSlot );
		}
		ShowTooltip( "Opens the face's material to change its colours and textures" );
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
		ShowTooltip( "Opens the material to change its colours and textures" );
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
	ShowTooltip( "Renames it once you press Enter or click away, F2 and the Model panel's menu rename it too" );
	if( ImGui::IsItemDeactivatedAfterEdit() )
	{
		RenameBone( bone, m_BoneName );
	}
	if( meshIndex >= 0 )
	{
		ImGui::Text( "%llu sub-meshes, %llu triangles", static_cast<unsigned long long>( meshData.subMeshes.size() ), static_cast<unsigned long long>( GetMeshTriangleCount( meshData ) ) );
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

void ModelEditor::DrawSelectionOperations()
{
	// Note: Vertices and edges only move, which Transform does
	const bool bFace    = m_SelectedFace != PolygonVertex::kNoIndex;
	const bool bSubMesh = !HasElementSelection() && m_SelectedBone >= 0 && m_SelectedSubMesh >= 0;
	const bool bMesh    = !HasElementSelection() && m_SelectedBone >= 0 && m_SelectedSubMesh < 0;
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
			if( ApplyGeometryEdit( "Merge Flat Faces", m_SelectedBone, [face, angle, smoothingAngle, &joined]( PolygonMesh& mesh ) { return ModelOperations::MergeFlatFaces( mesh, angle, smoothingAngle, { face }, &joined ) > 0; } ) && !joined.empty() )
			{
				m_SelectedFace = joined[0];
			}
		}

		// Note: The first triangle stays selected
		ImGui::BeginDisabled( GetSelectedGeometry()->polygons[m_SelectedFace].vertexCount <= 3 );
		if( ToolButton( "Triangulate", "Cuts this face into triangles, like Blender's Triangulate Faces, the same way drawing already does, so nothing on screen moves" ) )
		{
			const u32        face = m_SelectedFace;
			std::vector<u32> firstTriangles;
			if( ApplyGeometryEdit( "Triangulate", m_SelectedBone, [face, &firstTriangles]( PolygonMesh& mesh ) { return ModelOperations::Triangulate( mesh, { face }, &firstTriangles ) > 0; } ) && !firstTriangles.empty() )
			{
				m_SelectedFace = firstTriangles[0];
			}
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
		ShowTooltip( "How much neighbouring faces may bend and still count as flat, for merging them" );
		if( ToolButton( "Merge flat faces", bMesh ? "Joins this mesh's neighbouring faces that lie flat against each other into convex polygons, like Blender's Limited Dissolve. Not across UV seams, mirrored textures or materials. Joined faces are smoothed again with the smooth angle" : "Joins this sub-mesh's neighbouring faces that lie flat against each other into convex polygons, like Blender's Limited Dissolve. Not across UV seams or mirrored textures. Joined faces are smoothed again with the smooth angle" ) )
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

void ModelEditor::AddBoneUnder( u32 parent )
{
	const ModelAsset& asset       = m_Model.GetAsset();
	Matrix44          modelMatrix = Matrix44();
	if( parent < asset.GetBoneCount() )
	{
		// Note: As long as the parent's own bone, the way it points, or a tenth of a metre along its Y
		modelMatrix        = GetPosedObjectMatrix( parent );
		const Vec3 joint   = Vec3( modelMatrix.col[3] );
		const u32  grandpa = asset.skeleton.bones[parent].parent;
		const Vec3 parentY = Vec3( modelMatrix.col[1] );
		Vec3       along   = ( parentY.LengthSq() > 0.0f ? parentY.Normalized() : Vec3::V_Up ) * Scalar( 0.1f );
		if( grandpa < asset.GetBoneCount() && asset.bones[grandpa].bJoint )
		{
			const Vec3 fromGrandpa = joint - Vec3( GetPosedObjectMatrix( grandpa ).col[3] );
			along                  = fromGrandpa.LengthSq() > 1e-12f ? fromGrandpa : along;
		}
		modelMatrix.col[3] = Vec4( joint + along, 1.0f );
	}

	u32 added = ModelAsset::kNoIndex;
	if( ApplyEdit( "Add Bone", [parent, &modelMatrix, &added]( ModelAsset& edited ) {
		    added = ModelOperations::AddBone( edited, parent, modelMatrix );
		    return added != ModelAsset::kNoIndex;
	    } ) )
	{
		m_SelectedBone    = static_cast<int>( added );
		m_SelectedSubMesh = -1;
		ClearElementSelection();
		m_bRevealSelection = true;
	}
}

void ModelEditor::DrawWeightTools()
{
	const PolygonMesh* geometry = GetSelectedGeometry();
	const ModelAsset&  asset    = m_Model.GetAsset();
	const bool         bBones   = std::any_of( asset.bones.begin(), asset.bones.end(), []( const ModelAsset::BoneDetails& details ) { return details.bJoint; } );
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
			m_Model.UpdateLiveEdit( [meshIndex, &positions, bone, weight]( ModelAsset& edited ) { ModelOperations::SetBoneWeight( edited, meshIndex, positions, bone, weight ); } );
		}
		ImGui::SameLine();
		if( ImGui::SmallButton( "x" ) )
		{
			ApplyEdit( "Remove Weight", [meshIndex, &positions, bone]( ModelAsset& edited ) { return ModelOperations::SetBoneWeight( edited, meshIndex, positions, bone, 0.0f ); } );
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
				ApplyEdit( "Assign Weight", [meshIndex, &positions, bone, weight]( ModelAsset& edited ) { return ModelOperations::SetBoneWeight( edited, meshIndex, positions, bone, weight ); } );
				m_WeightBone = static_cast<int>( bone );
			}
			ImGui::PopID();
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "Gives the selected vertices that bone at the weight, the other bones scaled to make up the rest. The mesh gets a skin when it has none" );

	if( ToolButton( "Normalize", "Scales each selected vertex's weights to add up to 1" ) )
	{
		ApplyEdit( "Normalize Weights", [meshIndex, &positions]( ModelAsset& edited ) { return ModelOperations::NormalizeWeights( edited, meshIndex, positions ); } );
	}
}

void ModelEditor::DrawWeights( const Matrix44& transform )
{
	// Note: At rest only, the meshes are drawn posed while a clip is shown
	const ModelAsset& asset = m_Model.GetAsset();
	if( GetShownClip() != nullptr || m_WeightBone < 0 || m_WeightBone >= static_cast<int>( asset.GetBoneCount() ) )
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

		const PolygonMesh& mesh     = skinned.geometry;
		const Matrix44     matrix   = transform * asset.GetMeshMatrix( meshIndex );
		auto               weightAt = [&]( u32 position ) {
			float weight = 0.0f;
			for( const VertexWeight& entry : position < mesh.weights.size() ? mesh.weights[position] : std::vector<VertexWeight>() )
			{
				weight += entry.bone == bone ? entry.weight : 0.0f;
			}
			return weight;
		};
		auto colourOf = []( float weight ) {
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
			const Vec3 first         = Vec3( matrix * Vec4( mesh.positions[firstPosition], 1.0f ) );
			for( u32 i = 1; i + 1 < polygon.vertexCount; ++i )
			{
				const u32   b      = mesh.vertices[polygon.firstVertex + i].position;
				const u32   c      = mesh.vertices[polygon.firstVertex + i + 1].position;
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

	if( m_SelectedBone >= 0 && GetSelectedGeometry() == nullptr )
	{
		DrawBoneTransformTools();
		return;
	}

	// Note: With nothing selected the pending transform only changes the model once applied
	const u64         selectedCount = GetSelectedPositions().size();
	const bool        bSelection    = selectedCount > 0;
	const std::string note          = bSelection ? "Moves the " + std::to_string( selectedCount ) + " selected vertices around their centre" : std::string( "Moves the whole model, Apply bakes it into the vertices" );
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

void ModelEditor::DrawBoneTransformTools()
{
	// Note: In the file's units, as both are shown, so a bound bone shows where it was bound
	const ModelAsset& asset        = m_Model.GetAsset();
	const u32         bone         = static_cast<u32>( m_SelectedBone );
	const u32         parent       = asset.skeleton.bones[bone].parent;
	const Matrix44    parentObject = parent < asset.GetBoneCount() ? GetPosedObjectMatrix( parent ) : asset.skeleton.rootMatrix;
	Transform         local        = GetPosedLocal( bone );
	const bool        bReadOnly    = GetShownClip() != nullptr && !m_bAutoKey;

	if( GetShownClip() != nullptr )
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
		MoveSelectedBone( parentObject * local.ToMatrix44(), verb );
	}

	// Note: In metres, the model as it is drawn
	const Vec3 world = Vec3( GetPendingTransform().ToMatrix44() * GetPosedObjectMatrix( bone ) * Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );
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

	// Note: A model in centimetres is 100 times too big for the engine's metres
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

	// Note: Edits that change the surface smooth the polygons they touch with the angle too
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

	if( ToolButton( "Triangulate faces", "Cuts every face with more than three vertices into triangles, like Blender's Triangulate Faces, the same way drawing already does, so nothing on screen moves" ) )
	{
		ApplyEdit( "Triangulate Faces", []( ModelAsset& asset ) { return ModelOperations::Triangulate( asset ) > 0; } );
	}

	ImGui::Separator();
	Inspector::EditSlider( "Merge distance", m_MergeDistance, 0.0f, 0.01f, "%.5f" );
	ShowTooltip( "How close vertices must be to merge, in model units" );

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
	if( ImGui::Button( m_bAnimationPlays ? "Pause" : "Play" ) )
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
		const ::Transform local = GetPosedLocal( keyBone );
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
	auto      drawKey = [&]( float x, ImU32 colour ) {
		drawList->AddQuadFilled( ImVec2( x, middleY - radius ), ImVec2( x + radius, middleY ), ImVec2( x, middleY + radius ), ImVec2( x - radius, middleY ), colour );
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
				ImGui::PushStyleColor( ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4( GetAxisColour( axis, true ) ) );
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
		drawList->AddPolyline( points.data(), static_cast<int>( points.size() ), GetAxisColour( ref.axis, bSelected ), ImDrawFlags_None, bSelected ? 2.0f : 1.0f );
		for( u64 i = 0; i < curve->keys.size(); ++i )
		{
			const ImVec2 at( xOf( frameOfKey( curve->keys[i] ) ), yOf( curve->keys[i].value ) );
			const bool   bThisKey = bSelected && static_cast<int>( i ) == m_SelectedKey;
			drawList->AddRectFilled( ImVec2( at.x - 3.0f, at.y - 3.0f ), ImVec2( at.x + 3.0f, at.y + 3.0f ), bThisKey ? ImGui::GetColorU32( kColorAccentBright ) : GetAxisColour( ref.axis, bSelected ) );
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
	if( clip == nullptr || data.skeletonData.IsEmpty() || static_cast<u64>( m_AnimationClip ) >= data.animationLib.clips.size() )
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
		}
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

Transform ModelEditor::GetPosedLocal( u32 bone ) const
{
	if( bone < m_Skeleton.GetBoneCount() )
		return m_Skeleton.GetLocalTransform( bone );

	const ModelAsset& asset        = m_Model.GetAsset();
	const u32         parent       = bone < asset.GetBoneCount() ? asset.skeleton.bones[bone].parent : ModelAsset::kNoIndex;
	const Matrix44    parentObject = parent < asset.GetBoneCount() ? GetPosedObjectMatrix( parent ) : asset.skeleton.rootMatrix;

	// Note: Inside a parent squashed flat, the bone's own transform
	if( !parentObject.IsInvertible() )
		return bone < asset.GetBoneCount() ? asset.skeleton.bones[bone].defaultTransform : Transform();

	return Transform::FromMatrix44( parentObject.Inverse() * GetPosedObjectMatrix( bone ) );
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

void ModelEditor::DrawImportPopup()
{
	constexpr const char* kImportPopup = "Import Model";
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
	constexpr const char* kSaveAsPopup = "Save Model As";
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

		ImGui::TextDisabled( "Full path of the .obj or .fbx file to write" );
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
