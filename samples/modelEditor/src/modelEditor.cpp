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
#include <math/mathHelpers.h>
#include <math/matrix.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>

#include <imgui.h>
#include <imgui_internal.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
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

// Note: The engine's plane, which faces up, stretched under the model
constexpr const char* kGroundModel = "plane";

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

// Note: The materials a sub-mesh can use: none, then every material of the model's libraries, each name once
std::vector<std::string> GetMaterialChoices( const ModelData& data )
{
	std::vector<std::string> choices = { "" };
	ResourceManager&         manager = App::GetSession().GetResourceManager();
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

	m_SelectedMesh    = -1;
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
	m_SelectedMesh    = -1;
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

bool ModelEditor::ApplyEdit( std::string_view label, const std::function<bool( PolygonMesh& )>& edit )
{
	if( !m_Model.Apply( label, edit ) )
		return false;

	ClampSelection();
	ShowModel();
	return true;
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
	return ApplyEdit( "Apply Transform", [&matrix]( PolygonMesh& mesh ) {
		ModelOperations::Transform( mesh, matrix );
		return true;
	} );
}

std::vector<u32> ModelEditor::GetSelectedPositions() const
{
	const PolygonMesh& mesh = m_Model.GetMesh();
	if( m_SelectedVertex != PolygonCorner::kNoIndex )
		return { m_SelectedVertex };

	if( m_bEdgeSelected )
		return { m_SelectedEdge.a, m_SelectedEdge.b };

	if( m_SelectedFace != PolygonCorner::kNoIndex )
		return ModelSelection::GetPolygonPositions( mesh, m_SelectedFace );

	if( m_SelectedMesh >= 0 )
		return ModelSelection::GetMeshPositions( mesh, static_cast<u32>( m_SelectedMesh ), m_SelectedSubMesh );

	return {};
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

	// Note: The selection's centre in the world, or the whole model's pending transform when nothing is selected
	const std::vector<u32> positions = GetSelectedPositions();
	if( positions.empty() )
	{
		outTransform = GetPendingTransform();
		return true;
	}

	const Vec3 centre = Vec3( GetPendingTransform().ToMatrix44() * Vec4( ModelSelection::GetCentre( m_Model.GetMesh(), positions ), 1.0f ) );
	outTransform      = Transform( centre, Quat(), Vec3::V_One );
	return true;
}

void ModelEditor::SetGizmoTarget( const Transform& transform )
{
	if( !m_Model.IsLiveEditing() )
	{
		const std::vector<u32> positions = GetSelectedPositions();
		if( positions.empty() )
		{
			SetPendingTransform( transform );
			return;
		}

		// Note: The drag starts from where the gizmo was, and every frame moves the vertices from where they started
		const PolygonMesh& mesh = m_Model.GetMesh();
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

	const Matrix44 move  = ModelSelection::GetLocalMove( m_SelectionDrag.start.ToMatrix44(), transform.ToMatrix44(), GetPendingTransform().ToMatrix44() );
	const float    angle = m_AutoSmoothAngle;
	m_Model.UpdateLiveEdit( [this, &move, angle]( PolygonMesh& mesh ) {
		for( u64 i = 0; i < m_SelectionDrag.positions.size(); ++i )
		{
			mesh.positions[m_SelectionDrag.positions[i]] = Vec3( move * Vec4( m_SelectionDrag.startPositions[i], 1.0f ) );
		}

		// Note: The faces around the moved vertices are smoothed again, like Blender's Auto Smooth
		ModelOperations::AutoSmooth( mesh, angle, m_SelectionDrag.polygons );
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
	if( m_SelectedMesh >= static_cast<int>( meshes.size() ) )
	{
		m_SelectedMesh    = -1;
		m_SelectedSubMesh = -1;
		return;
	}

	if( m_SelectedMesh >= 0 && m_SelectedSubMesh >= static_cast<int>( meshes[m_SelectedMesh].subMeshes.size() ) )
	{
		m_SelectedSubMesh = -1;
	}

	// Note: Edits that keep the vertices and faces where they are, like moving them, keep the selection
	const PolygonMesh& mesh = m_Model.GetMesh();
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
		projection.modelViewProjection = camera->GetProjectionMatrix( projection.size ) * camera->GetViewMatrix() * GetPendingTransform().ToMatrix44();
	}
	return projection;
}

void ModelEditor::OnViewportPicked( const PickResult& result, Vec2 pixel )
{
	ClearElementSelection();

	// Note: Only the model counts, a click on the ground or the sky clears the selection
	const Entity*                modelEntity = FindPreviewEntity( m_ModelId );
	const PreviewModelComponent* preview     = modelEntity != nullptr ? modelEntity->GetComponent<PreviewModelComponent>() : nullptr;
	const std::vector<u32>&      polygonOf   = m_Model.GetLookups().triangleToPolygon;
	if( preview == nullptr || result.renderable != static_cast<const Renderable*>( preview ) || result.triangle >= polygonOf.size() )
	{
		m_SelectedMesh    = -1;
		m_SelectedSubMesh = -1;
		return;
	}

	const PolygonMesh& mesh    = m_Model.GetMesh();
	const u32          polygon = polygonOf[result.triangle];
	m_SelectedMesh             = static_cast<int>( mesh.polygons[polygon].mesh );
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
		ShowTooltip( "Writes the model back to its .obj file. Its materials stay in their .mtl files" );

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
		ImGui::SetNextItemWidth( 120.0f * GetDisplayScale() );
		ImGui::SliderFloat( "Normal length", &m_NormalLength, 0.001f, 0.1f, "%.3f", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp );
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
	DrawModelPanel();
	DrawInspector();
	DrawAssetPanel();
	DrawStatistics();
	DrawImportPopup();
	DrawSaveAsPopup();
	DrawRenamePopup();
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
	if( ImGui::IsKeyChordPressed( ImGuiKey_F2 ) && m_SelectedMesh >= 0 && !HasElementSelection() )
	{
		RequestRename( m_SelectedMesh );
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

	ImGuiID inspectorNode = 0;
	ImGuiID middleNode    = 0;
	ImGui::DockBuilderSplitNode( remainingNode, ImGuiDir_Right, 0.25f, &inspectorNode, &middleNode );

	ImGuiID statisticsNode = 0;
	ImGuiID centerNode     = 0;
	ImGui::DockBuilderSplitNode( middleNode, ImGuiDir_Down, 0.06f, &statisticsNode, &centerNode );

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

	// Note: Before the selection, so the selection is drawn on top of it
	if( m_bDebugDrawMesh && m_SelectedMesh >= 0 )
	{
		DrawMeshDebug( matrix );
	}

	// Note: A vertex, edge or face is highlighted alone, the box of the mesh it is in would only hide it
	if( HasElementSelection() )
	{
		DrawElementHighlight( matrix );
	}
	else
	{
		debugDraw::DrawBox( GetSelectionBoundingVolume( data, m_SelectedMesh, m_SelectedSubMesh ), matrix, ToColor( kColorAccentBright ), false );
	}

	if( m_bShowNormals )
	{
		DrawNormals( matrix );
	}
}

void ModelEditor::DrawMeshDebug( const Matrix44& transform )
{
	const PolygonMesh& mesh = m_Model.GetMesh();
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
		if( static_cast<int>( polygon.mesh ) != m_SelectedMesh )
			continue;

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
	const PolygonMesh& mesh    = m_Model.GetMesh();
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
			const bool bMeshShown    = m_SelectedMesh < 0 || m_SelectedMesh == meshIndex;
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
	if( !ApplyEdit( "Rename Mesh", [meshIndex, name]( PolygonMesh& mesh ) { return ModelOperations::RenameMesh( mesh, meshIndex, name ); } ) )
		return false;

	// Note: The Inspector's name field reads the new name
	m_MeshNameIndex = -1;
	return true;
}

bool ModelEditor::MergeMeshInto( int meshIndex, int targetIndex )
{
	if( !ApplyEdit( "Merge Meshes", [meshIndex, targetIndex]( PolygonMesh& mesh ) { return ModelOperations::MergeMeshes( mesh, targetIndex, meshIndex ); } ) )
		return false;

	// Note: The merged mesh is gone, the target moves up one when the merged mesh came before it
	m_SelectedMesh    = targetIndex > meshIndex ? targetIndex - 1 : targetIndex;
	m_SelectedSubMesh = -1;
	m_MeshNameIndex   = -1;
	ClearElementSelection();
	return true;
}

bool ModelEditor::DeleteMesh( int meshIndex )
{
	if( !ApplyEdit( "Delete Mesh", [meshIndex]( PolygonMesh& mesh ) { return ModelOperations::DeleteMesh( mesh, meshIndex ); } ) )
		return false;

	m_SelectedMesh    = -1;
	m_SelectedSubMesh = -1;
	m_MeshNameIndex   = -1;
	ClearElementSelection();
	return true;
}

bool ModelEditor::SetSubMeshMaterial( int meshIndex, int subMeshIndex, const std::string& materialSlot )
{
	if( !ApplyEdit( "Change Material", [meshIndex, subMeshIndex, materialSlot]( PolygonMesh& mesh ) { return ModelOperations::SetMaterialSlot( mesh, meshIndex, subMeshIndex, materialSlot ); } ) )
		return false;

	// Note: The sub-mesh can join another one using that material, so its mesh stays selected instead
	m_SelectedMesh    = meshIndex;
	m_SelectedSubMesh = -1;
	ClearElementSelection();
	return true;
}

bool ModelEditor::SplitSubMesh( int meshIndex, int subMeshIndex )
{
	if( !ApplyEdit( "Split Sub-mesh", [meshIndex, subMeshIndex]( PolygonMesh& mesh ) { return ModelOperations::SplitSubMesh( mesh, meshIndex, subMeshIndex ); } ) )
		return false;

	// Note: The new mesh comes right after the old one
	m_SelectedMesh    = meshIndex + 1;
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

bool ModelEditor::DrawMergeTargets( int meshIndex )
{
	const std::vector<MeshData>& meshes = m_Model.GetDrawData().meshes;
	for( int target = 0; target < static_cast<int>( meshes.size() ); ++target )
	{
		if( target == meshIndex )
			continue;

		ImGui::PushID( target );
		const bool bChosen = ImGui::MenuItem( meshes[target].name.empty() ? "(unnamed)" : meshes[target].name.c_str() );
		ImGui::PopID();
		if( bChosen )
			return MergeMeshInto( meshIndex, target );
	}
	return false;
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
	if( ImGui::BeginMenu( "Merge into", m_Model.GetDrawData().meshes.size() > 1 ) )
	{
		bEdited = DrawMergeTargets( meshIndex );
		ImGui::EndMenu();
	}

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

			// Note: An edit from a row's menu rebuilds the list, so drawing it stops there for this frame
			bool                         bEdited = false;
			const std::vector<MeshData>& meshes  = m_Model.GetDrawData().meshes;
			for( int meshIndex = 0; meshIndex < static_cast<int>( meshes.size() ) && !bEdited; ++meshIndex )
			{
				const MeshData& mesh = meshes[meshIndex];

				ImGuiTreeNodeFlags meshFlags = ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_SpanAvailWidth;
				if( meshIndex == m_SelectedMesh && m_SelectedSubMesh < 0 )
				{
					meshFlags |= ImGuiTreeNodeFlags_Selected;
				}

				const std::string meshLabel = ( mesh.name.empty() ? std::string( "(unnamed)" ) : mesh.name ) + "  " + std::to_string( GetMeshTriangleCount( mesh ) ) + " tris";
				// Note: After a click in the Viewport, the picked mesh opens to show its sub-mesh and scrolls into view
				const bool bRevealHere = m_bRevealSelection && meshIndex == m_SelectedMesh;
				if( bRevealHere && m_SelectedSubMesh >= 0 )
				{
					ImGui::SetNextItemOpen( true );
				}

				const bool bOpen = ImGui::TreeNodeEx( reinterpret_cast<void*>( static_cast<intptr_t>( meshIndex ) ), meshFlags, "%s", meshLabel.c_str() );
				if( bRevealHere )
				{
					ImGui::SetScrollHereY();
					m_bRevealSelection = false;
				}
				if( ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen() )
				{
					m_SelectedMesh    = meshIndex;
					m_SelectedSubMesh = -1;
					ClearElementSelection();
				}

				// Note: Right clicking a row selects it and opens what can be done with it
				if( ImGui::BeginPopupContextItem() )
				{
					if( ImGui::IsWindowAppearing() )
					{
						m_SelectedMesh    = meshIndex;
						m_SelectedSubMesh = -1;
						ClearElementSelection();
					}
					bEdited = DrawMeshContextMenu( meshIndex );
					ImGui::EndPopup();
				}

				if( bOpen )
				{
					for( int subMeshIndex = 0; subMeshIndex < static_cast<int>( mesh.subMeshes.size() ) && !bEdited; ++subMeshIndex )
					{
						const SubMeshData& subMesh       = mesh.subMeshes[subMeshIndex];
						const std::string  subMeshLabel  = std::string( GetSlotLabel( subMesh.materialSlot ) ) + "  " + std::to_string( subMesh.indexCount / 3 ) + " tris";
						const bool         bSelected     = meshIndex == m_SelectedMesh && subMeshIndex == m_SelectedSubMesh;
						const int          subMeshItemId = meshIndex * 1000 + subMeshIndex;

						ImGui::PushID( subMeshItemId );
						if( ImGui::Selectable( subMeshLabel.c_str(), bSelected ) )
						{
							m_SelectedMesh    = meshIndex;
							m_SelectedSubMesh = subMeshIndex;
							ClearElementSelection();
						}

						if( ImGui::BeginPopupContextItem() )
						{
							if( ImGui::IsWindowAppearing() )
							{
								m_SelectedMesh    = meshIndex;
								m_SelectedSubMesh = subMeshIndex;
								ClearElementSelection();
							}
							bEdited = DrawSubMeshContextMenu( meshIndex, subMeshIndex );
							ImGui::EndPopup();
						}
						ImGui::PopID();
					}

					ImGui::TreePop();
				}
			}

			// Note: Clicking empty space clears the selection
			if( ImGui::IsWindowHovered() && ImGui::IsMouseClicked( ImGuiMouseButton_Left ) && !ImGui::IsAnyItemHovered() )
			{
				m_SelectedMesh    = -1;
				m_SelectedSubMesh = -1;
				ClearElementSelection();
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
	const PolygonMesh&           mesh   = m_Model.GetMesh();
	const std::vector<MeshData>& meshes = m_Model.GetDrawData().meshes;
	const char*                  title  = nullptr;
	if( HasElementSelection() )
	{
		title = ModelSelection::GetModeName( m_SelectionMode );
	}
	else if( m_SelectedMesh >= 0 )
	{
		title = m_SelectedSubMesh >= 0 ? "Sub-mesh" : "Mesh";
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

	// Note: In the model's own space, before the pending transform
	if( m_SelectedVertex != PolygonCorner::kNoIndex )
	{
		const Vec3& position = mesh.positions[m_SelectedVertex];
		ImGui::Text( "Vertex %u", m_SelectedVertex );
		ImGui::Text( "Position %.4f, %.4f, %.4f", position.x, position.y, position.z );
		ImGui::Text( "In %u faces", ModelSelection::CountFacesAtVertex( mesh, m_SelectedVertex ) );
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
		return;
	}

	const int       meshIndex = m_SelectedMesh;
	const MeshData& meshData  = meshes[meshIndex];
	if( m_SelectedSubMesh >= 0 )
	{
		// Note: A sub-mesh has no name of its own, it is the part of its mesh drawn with one material
		const SubMeshData& subMesh = meshData.subMeshes[m_SelectedSubMesh];
		ImGui::Text( "In mesh %s", meshData.name.empty() ? "(unnamed)" : meshData.name.c_str() );
		ImGui::Text( "%u triangles", subMesh.indexCount / 3 );

		const bool bMaterialOpen = ImGui::BeginCombo( "Material", GetSlotLabel( subMesh.materialSlot ) );
		ShowTooltip( "Draws the sub-mesh with another material of the model's .mtl libraries. It joins a sub-mesh of the same mesh that already uses it" );
		if( bMaterialOpen )
		{
			DrawMaterialChoices( meshIndex, m_SelectedSubMesh );
			ImGui::EndCombo();
		}
		return;
	}

	// Note: The name field starts from the mesh's name whenever another mesh is selected or it is renamed elsewhere
	if( m_MeshNameIndex != meshIndex )
	{
		m_MeshNameIndex = meshIndex;
		std::strncpy( m_MeshName, meshData.name.c_str(), sizeof( m_MeshName ) - 1 );
		m_MeshName[sizeof( m_MeshName ) - 1] = '\0';
	}

	ImGui::InputText( "Name", m_MeshName, sizeof( m_MeshName ) );
	ShowTooltip( "Renames the mesh once you press Enter or click away, F2 and the Model panel's menu rename it too" );
	if( ImGui::IsItemDeactivatedAfterEdit() )
	{
		RenameMesh( meshIndex, m_MeshName );
	}
	ImGui::Text( "%llu sub-meshes, %llu triangles", static_cast<unsigned long long>( meshData.subMeshes.size() ), static_cast<unsigned long long>( GetMeshTriangleCount( meshData ) ) );
}

void ModelEditor::DrawSelectionOperations()
{
	// Note: Vertices and edges only move, which Transform does
	const bool bFace    = m_SelectedFace != PolygonCorner::kNoIndex;
	const bool bSubMesh = !HasElementSelection() && m_SelectedMesh >= 0 && m_SelectedSubMesh >= 0;
	const bool bMesh    = !HasElementSelection() && m_SelectedMesh >= 0 && m_SelectedSubMesh < 0;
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
			if( ApplyEdit( "Merge Flat Faces", [face, angle, smoothingAngle, &joined]( PolygonMesh& mesh ) { return ModelOperations::MergeFlatFaces( mesh, angle, smoothingAngle, { face }, &joined ) > 0; } ) && !joined.empty() )
			{
				m_SelectedFace = joined[0];
			}
		}

		// Note: The first triangle stays selected, a triangle has nothing to cut
		ImGui::BeginDisabled( m_Model.GetMesh().polygons[m_SelectedFace].cornerCount <= 3 );
		if( ToolButton( "Triangulate", "Cuts this face into triangles, like Blender's Triangulate Faces, the same way drawing already does, so nothing on screen moves" ) )
		{
			const u32        face = m_SelectedFace;
			std::vector<u32> firstTriangles;
			if( ApplyEdit( "Triangulate", [face, &firstTriangles]( PolygonMesh& mesh ) { return ModelOperations::Triangulate( mesh, { face }, &firstTriangles ) > 0; } ) && !firstTriangles.empty() )
			{
				m_SelectedFace = firstTriangles[0];
			}
		}
		ImGui::EndDisabled();
	}

	// Note: As the Asset tab's Auto Smooth, the same angle, but only for this mesh or sub-mesh, for a part whose file
	// normals are wrong while the rest are fine
	if( bMesh || bSubMesh )
	{
		Inspector::EditSlider( "Smooth angle", m_AutoSmoothAngle, 0.0f, 180.0f, "%.0f deg" );
		ShowTooltip( "Faces meeting at up to this angle look smooth, sharper edges stay hard. 0 gives flat faces, 180 smooths everything. Shared with the Asset tab and the edits that smooth again" );
		if( ToolButton( "Auto Smooth", bMesh ? "Works out this mesh's normals from its faces with the smooth angle, replacing the ones it has, like Blender's Auto Smooth" : "Works out this sub-mesh's normals from its faces with the smooth angle, replacing the ones it has, like Blender's Auto Smooth" ) )
		{
			const float            angle    = m_AutoSmoothAngle;
			const std::vector<u32> polygons = ModelSelection::GetMeshPolygons( m_Model.GetMesh(), static_cast<u32>( m_SelectedMesh ), m_SelectedSubMesh );
			ApplyEdit( "Auto Smooth", [angle, &polygons]( PolygonMesh& mesh ) {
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
			const std::vector<u32> polygons       = ModelSelection::GetMeshPolygons( m_Model.GetMesh(), static_cast<u32>( m_SelectedMesh ), m_SelectedSubMesh );
			ApplyEdit( "Merge Flat Faces", [flatAngle, smoothingAngle, &polygons]( PolygonMesh& mesh ) { return !polygons.empty() && ModelOperations::MergeFlatFaces( mesh, flatAngle, smoothingAngle, polygons ) > 0; } );
		}
	}

	if( bSubMesh )
	{
		const int meshIndex    = m_SelectedMesh;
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
		const int  meshIndex  = m_SelectedMesh;
		const bool bMergeOpen = ImGui::BeginCombo( "Merge into", "Choose a mesh" );
		ShowTooltip( "Moves this mesh's faces into the chosen mesh, joining sub-meshes that use the same material" );
		if( bMergeOpen )
		{
			DrawMergeTargets( meshIndex );
			ImGui::EndCombo();
		}

		if( ToolButton( "Delete mesh", "Removes the mesh's faces, and the vertices only they used" ) )
		{
			DeleteMesh( meshIndex );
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
		ApplyEdit( label, [&matrix]( PolygonMesh& mesh ) {
			ModelOperations::Transform( mesh, matrix );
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
		ApplyEdit( "Auto Smooth", [angle]( PolygonMesh& mesh ) {
			ModelOperations::AutoSmooth( mesh, angle );
			return true;
		} );
	}

	if( ToolButton( "Flip faces", "Turns every face around, for models that show their inside" ) )
	{
		ApplyEdit( "Flip Faces", []( PolygonMesh& mesh ) {
			ModelOperations::FlipFaces( mesh );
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
		ApplyEdit( "Merge Flat Faces", [angle, smoothingAngle]( PolygonMesh& mesh ) { return ModelOperations::MergeFlatFaces( mesh, angle, smoothingAngle ) > 0; } );
	}

	if( ToolButton( "Triangulate faces", "Cuts every face with more than three corners into triangles, like Blender's Triangulate Faces, the same way drawing already does, so nothing on screen moves" ) )
	{
		ApplyEdit( "Triangulate Faces", []( PolygonMesh& mesh ) { return ModelOperations::Triangulate( mesh ) > 0; } );
	}

	ImGui::Separator();
	Inspector::EditSlider( "Merge distance", m_MergeDistance, 0.0f, 0.01f, "%.5f" );
	ShowTooltip( "How close vertices must be to merge, in model units" );

	// Note: Only kept as an undo step when something changed
	if( ToolButton( "Merge by distance", "Merges vertices closer than the distance above into one, like Blender's Merge by Distance, so faces that met at a seam move together" ) )
	{
		const float distance = m_MergeDistance;
		const float angle    = m_AutoSmoothAngle;
		ApplyEdit( "Merge by Distance", [distance, angle]( PolygonMesh& mesh ) { return ModelOperations::MergeByDistance( mesh, distance, angle ) > 0; } );
	}

	if( ToolButton( "Remove unused", "Drops the vertices, UVs and normals no face uses" ) )
	{
		ApplyEdit( "Remove Unused", []( PolygonMesh& mesh ) { return ModelOperations::RemoveUnused( mesh ) > 0; } );
	}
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
		const PolygonMesh& mesh = m_Model.GetMesh();
		const Vec3         size = data.GetBoundingVolume().GetSize();
		ImGui::Text( "%llu vertices   %llu edges   %llu faces   %llu triangles   %llu meshes   %llu sub-meshes   %llu materials   size %.3f x %.3f x %.3f",
		             static_cast<unsigned long long>( mesh.positions.size() ),
		             static_cast<unsigned long long>( m_Model.GetEdgeCount() ),
		             static_cast<unsigned long long>( mesh.polygons.size() ),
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

		ImGui::TextDisabled( "Full path of an .obj file" );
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
