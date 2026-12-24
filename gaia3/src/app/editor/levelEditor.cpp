#include "levelEditor.h"

#include <app/app.h>
#include <app/components/cameraComponent.h>
#include <app/components/lightComponent.h>
#include <app/components/modelComponent.h>
#include <app/components/physicsComponent.h>
#include <app/editor/editorStyle.h>
#include <app/editor/inspector.h>
#include <app/scene/component.h>
#include <core/gfx/renderer/renderer.h>
#include <core/math/rasterizer.h>
#include <core/system/log.h>

#include <imgui.h>
#include <imgui_internal.h>

#include <algorithm>
#include <cstring>
#include <filesystem>

using namespace EditorStyle;

namespace
{
constexpr const char* kHierarchyWindow = "Hierarchy";
constexpr const char* kInspectorWindow = "Inspector";

constexpr float kToolbarMargin  = 8.0f;
constexpr float kEntityIconSize = 30.0f;

// Note: A border around the game while it is playing or paused, to remember that Stop undoes every change
void DrawPlayBorder( ImDrawList* drawList, Vec2 position, Vec2 size, float thickness )
{
	const PlayState state = App::GetSession().GetPlayState();
	if( state == PlayState::Stopped )
		return;

	// Note: Moved in by half the thickness, as the line is drawn on both sides of the rectangle
	const float  half  = thickness * 0.5f;
	const ImVec4 color = state == PlayState::Paused ? kColorOrange : kColorAccentBright;
	drawList->AddRect( ImVec2( position.x + half, position.y + half ), ImVec2( position.x + size.x - half, position.y + size.y - half ), ImGui::GetColorU32( color ), 0.0f, ImDrawFlags_None, thickness );
}
} // namespace

LevelEditor::LevelEditor( const EditorConfig& config )
    : EditorShell( config )
{
}

Level* LevelEditor::GetLevel() const
{
	return App::GetSession().GetCurrentLevel();
}

Entity* LevelEditor::GetSelectedEntity() const
{
	Level* level = GetLevel();
	if( level == nullptr )
		return nullptr;

	return level->FindEntity( m_SelectedEntityId );
}

void LevelEditor::SelectEntity( const Entity* entity )
{
	m_SelectedEntityId = entity != nullptr ? entity->GetId() : 0;
}

void LevelEditor::NewLevel()
{
	App::GetSession().Editor_Stop();
	App::GetSession().Editor_NewLevel();
	SelectEntity( nullptr );
}

bool LevelEditor::OpenLevel( std::string_view levelName )
{
	App::GetSession().Editor_Stop();
	if( !App::GetSession().OpenLevel( levelName ) )
		return false;

	// Note: Each level counts its entity ids from the start, so the old id could be another entity
	SelectEntity( nullptr );
	return true;
}

bool LevelEditor::SaveLevel()
{
	return App::GetSession().Editor_SaveCurrentLevel();
}

bool LevelEditor::SaveLevelAs( std::string_view fileName )
{
	std::filesystem::path path( fileName );
	if( !path.has_extension() )
	{
		path.replace_extension( ".lvl" );
	}

	return App::GetSession().Editor_SaveCurrentLevelAs( path.string() );
}

Entity* LevelEditor::CreateEntity( std::string_view name )
{
	Level* level = GetLevel();
	if( level == nullptr )
		return nullptr;

	Entity* entity = level->CreateEntity( name );
	SelectEntity( entity );
	return entity;
}

Entity* LevelEditor::CloneEntity( u64 id )
{
	Level* level = GetLevel();
	if( level == nullptr )
		return nullptr;

	Entity* clone = level->CloneEntity( id );
	if( clone != nullptr )
	{
		SelectEntity( clone );
	}

	return clone;
}

bool LevelEditor::DeleteEntity( u64 id )
{
	Level* level = GetLevel();
	return level != nullptr && level->RemoveEntity( id );
}

void LevelEditor::DrawMenus()
{
	if( ImGui::BeginMenu( "Level" ) )
	{
		DrawLevelMenu();
		ImGui::EndMenu();
	}

	DrawPhysicsMenu();
	DrawGizmoMenu();
	DrawSettingsMenu();
}

void LevelEditor::DrawLevelMenu()
{
	if( ImGui::MenuItem( "New" ) )
	{
		NewLevel();
	}

	const std::vector<std::string> levelNames = App::GetSession().GetResourceManager().GetResourceNames<Level>();
	if( ImGui::BeginMenu( "Open", !levelNames.empty() ) )
	{
		for( const std::string& levelName : levelNames )
		{
			if( ImGui::MenuItem( levelName.c_str() ) )
			{
				OpenLevel( levelName );
			}
		}

		ImGui::EndMenu();
	}

	const Level* level    = GetLevel();
	const bool   bCanSave = level != nullptr && App::GetSession().GetPlayState() == PlayState::Stopped;
	const bool   bSave    = ImGui::MenuItem( "Save", nullptr, false, bCanSave );
	const bool   bSaveAs  = ImGui::MenuItem( "Save As...", nullptr, false, bCanSave );

	// Note: A new level doesn't have a name yet, so Save asks for one
	if( bSaveAs || ( bSave && level->IsNew() ) )
	{
		m_bSaveAsRequested = true;
	}
	else if( bSave )
	{
		SaveLevel();
	}
}

void LevelEditor::DrawPhysicsMenu()
{
	if( ImGui::BeginMenu( "Physics" ) )
	{
		ImGui::SeparatorText( "Show" );
		ImGui::MenuItem( "Colliders", nullptr, &m_PhysicsDraw.bColliders );
		ImGui::SetItemTooltip( "Static in blue, kinematic in pink and dynamic in green, darker while asleep.\nOrange for those that only detect or ignore" );
		ImGui::MenuItem( "Contacts", nullptr, &m_PhysicsDraw.bContacts );
		ImGui::SetItemTooltip( "Where the last step pushed, with an arrow along each push" );
		ImGui::MenuItem( "Islands", nullptr, &m_PhysicsDraw.bIslands );
		ImGui::SetItemTooltip( "Bodies that touch or are joined, in gray when asleep" );
		ImGui::MenuItem( "Trees", nullptr, &m_PhysicsDraw.bTrees );
		ImGui::SetItemTooltip( "The boxes the broad phase finds near colliders with.\nGray for what never moves, cyan for the rest" );

		if( const Level* level = GetLevel() )
		{
			const PhysicsWorld& world = level->GetPhysicsWorld();
			ImGui::SeparatorText( "Last step" );
			ImGui::TextDisabled( "Actors %llu, bodies %llu, %llu asleep", world.GetActors().size(), world.GetBodies().size(), world.Editor_GetAsleepCount() );
			ImGui::TextDisabled( "Pairs %llu, contacts %llu, detected %llu", world.GetPairs().size(), world.GetContacts().size(), world.GetDetectedPairs().size() );
		}

		ImGui::EndMenu();
	}
}

void LevelEditor::DrawPhysics()
{
	const Level* level = GetLevel();
	if( level == nullptr )
		return;

	level->GetPhysicsWorld().Editor_DebugDraw( m_PhysicsDraw );

	const Entity*       entity = GetSelectedEntity();
	const PhysicsActor* actor  = entity != nullptr ? entity->GetActor() : nullptr;
	if( actor != nullptr && !m_PhysicsDraw.bColliders && App::GetSession().GetPlayState() != PlayState::Playing )
	{
		actor->Editor_DebugDraw();
	}
}

void LevelEditor::DrawPanels()
{
	if( !DisplaysRenderTarget() )
	{
		DrawFloatingPlayBar();
	}

	DrawHierarchy();
	DrawInspector();
	DrawPhysics();

	// Note: Drawn outside of the menu bar, so the popup works in both layouts
	DrawSaveAsPopup();
}

void LevelEditor::BuildDockLayout( u32& viewportNode )
{
	ImGuiID hierarchyNode = 0;
	ImGuiID remainingNode = 0;
	ImGui::DockBuilderSplitNode( viewportNode, ImGuiDir_Left, 0.2f, &hierarchyNode, &remainingNode );

	ImGuiID inspectorNode = 0;
	ImGuiID centerNode    = 0;
	ImGui::DockBuilderSplitNode( remainingNode, ImGuiDir_Right, 0.25f, &inspectorNode, &centerNode );

	ImGui::DockBuilderDockWindow( kHierarchyWindow, hierarchyNode );
	ImGui::DockBuilderDockWindow( kInspectorWindow, inspectorNode );
	viewportNode = centerNode;
}

bool LevelEditor::GetGizmoTarget( ScaledTransform& outTransform ) const
{
	const Entity* entity = GetSelectedEntity();
	if( entity == nullptr )
		return false;

	outTransform = entity->GetTransform();
	return true;
}

void LevelEditor::SetGizmoTarget( const ScaledTransform& transform )
{
	if( Entity* entity = GetSelectedEntity() )
	{
		entity->SetTransform( transform );
	}
}

const Entity* LevelEditor::FindEntityOf( const Renderable* renderable ) const
{
	const Level* level = GetLevel();
	if( renderable == nullptr || level == nullptr )
		return nullptr;

	for( const unique<Entity>& entity : level->GetEntities() )
	{
		if( entity->GetComponent<ModelComponent>() == renderable )
			return entity.get();
	}
	return nullptr;
}

void LevelEditor::OnViewportPicked( const PickResult& result, Vec2 pixel )
{
	// Note: The icons are drawn over everything, so a click tests them first
	if( const Entity* entity = FindEntityIconAt( pixel, App::GetRenderer().GetRenderTarget().GetSize() ) )
	{
		SelectEntity( entity );
		return;
	}

	SelectEntity( FindEntityOf( result.renderable ) );
}

bool LevelEditor::DrawViewportOverlay( Vec2 position, Vec2 size )
{
	const float margin = kToolbarMargin * GetDisplayScale();
	DrawPlayBorder( ImGui::GetWindowDrawList(), position, size, 2.0f * GetDisplayScale() );

	PushToolbarStyle( GetDisplayScale() );
	ImGui::SetCursorScreenPos( ImVec2( position.x + margin, position.y + margin ) );
	const bool bOverGizmo = GetGizmo().DrawButtons();
	PopToolbarStyle();

	return DrawPlayButtons( position.x + size.x * 0.5f, position.y + margin ) || bOverGizmo;
}

void LevelEditor::DrawViewportMarks( ImDrawList* drawList, Vec2 position, Vec2 size )
{
	const float   iconSize = kEntityIconSize * GetDisplayScale();
	const Entity* selected = GetSelectedEntity();
	for( const EntityIcon& icon : FindEntityIcons( rect{ static_cast<int>( size.x ), static_cast<int>( size.y ) } ) )
	{
		// Note: Drawn on a dark disc, so the icon can be seen over any scene
		const Vec2   center    = position + icon.pixel;
		const bool   bSelected = icon.entity == selected;
		const ImVec2 middle( center.x, center.y );
		drawList->AddCircleFilled( middle, iconSize * 0.5f, ImGui::GetColorU32( WithAlpha( bSelected ? kColorAccent : kColorStrip, 0.7f ) ) );
		if( bSelected )
		{
			drawList->AddCircle( middle, iconSize * 0.5f, ImGui::GetColorU32( kColorAccentBright ), 0, 1.5f * GetDisplayScale() );
		}
		EditorIcons::Draw( drawList, icon.icon, center, iconSize * 0.62f, kColorTextBright );
	}
}

std::vector<LevelEditor::EntityIcon> LevelEditor::FindEntityIcons( rect size ) const
{
	std::vector<EntityIcon> icons;
	const Level*            level  = GetLevel();
	const RenderCamera*     camera = App::GetRenderer().GetCamera();
	if( level == nullptr || camera == nullptr || size.x <= 0 || size.y <= 0 || App::GetSession().GetPlayState() == PlayState::Playing )
		return icons;

	const Matrix44         view = camera->GetViewMatrix();
	const ScreenProjection projection{ camera->GetProjectionMatrix( size ) * view, view, size };
	std::vector<float>     depths;
	for( const unique<Entity>& entity : level->GetEntities() )
	{
		// Note: The camera in use has no icon, as it would always be in the middle of the view
		const CameraComponent* cameraComponent = entity->GetComponent<CameraComponent>();
		EntityIcon             icon;
		icon.entity = entity.get();
		if( entity->GetComponent<DirectionalLightComponent>() != nullptr )
		{
			icon.icon = EditorIcon::Sun;
		}
		else if( entity->GetComponent<LightComponent>() != nullptr )
		{
			icon.icon = EditorIcon::PointLight;
		}
		else if( cameraComponent != nullptr && cameraComponent != camera )
		{
			icon.icon = EditorIcon::Camera;
		}
		else
		{
			continue;
		}

		float      depth  = 0.0f;
		const bool bDrawn = entity->GetComponent<ModelComponent>() != nullptr;
		if( bDrawn || !projection.Project( entity->GetPosition(), icon.pixel, depth ) )
			continue;

		// Note: Sorted from far to near, so the nearest icon is drawn over the others
		const auto behind = std::lower_bound( depths.begin(), depths.end(), depth, []( float a, float b ) { return a > b; } );
		icons.insert( icons.begin() + ( behind - depths.begin() ), icon );
		depths.insert( behind, depth );
	}
	return icons;
}

Entity* LevelEditor::FindEntityIconAt( Vec2 pixel, rect size ) const
{
	const float                   radius = kEntityIconSize * GetDisplayScale() * 0.5f;
	const std::vector<EntityIcon> icons  = FindEntityIcons( size );
	const auto                    found  = std::find_if( icons.rbegin(), icons.rend(), [&]( const EntityIcon& icon ) { return icon.pixel.DistanceSq( pixel ) <= radius * radius; } );
	return found != icons.rend() ? found->entity : nullptr;
}

void LevelEditor::DrawFloatingPlayBar()
{
	const ImVec2 canvas = ImGui::GetIO().DisplaySize;
	const float  top    = GetMenuBarHeight();
	DrawPlayBorder( ImGui::GetBackgroundDrawList(), Vec2( 0.0f, top ), Vec2( canvas.x, canvas.y - top ), 2.0f * GetDisplayScale() );

	const float margin = kToolbarMargin * GetDisplayScale();
	ImGui::SetNextWindowPos( ImVec2( canvas.x * 0.5f, top ), ImGuiCond_Always, ImVec2( 0.5f, 0.0f ) );
	ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( margin, margin ) );
	constexpr ImGuiWindowFlags kFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoFocusOnAppearing;
	if( ImGui::Begin( "##PlayBar", nullptr, kFlags ) )
	{
		DrawPlayButtons( canvas.x * 0.5f, top + margin );
	}
	ImGui::End();
	ImGui::PopStyleVar();
}

bool LevelEditor::DrawPlayButtons( float centerX, float top )
{
	PushToolbarStyle( GetDisplayScale() );

	constexpr int   kButtonCount = 3;
	const float     spacing      = 4.0f * GetDisplayScale();
	const float     width        = ImGui::GetFrameHeight() * kButtonCount + spacing * ( kButtonCount - 1 );
	Session&        session      = App::GetSession();
	const PlayState state        = session.GetPlayState();
	const bool      bStopped     = state == PlayState::Stopped;
	const bool      bPaused      = state == PlayState::Paused;
	bool            bOver        = false;

	ImGui::SetCursorScreenPos( ImVec2( centerX - width * 0.5f, top ) );
	if( EditorIcons::Button( "Play", bStopped ? EditorIcon::Play : EditorIcon::Stop, bStopped ? "Play: run the game" : "Stop: put the level back as it was before Play", !bStopped ) )
	{
		if( bStopped )
		{
			session.Play();
		}
		else
		{
			session.Editor_Stop();
		}
	}
	bOver |= ImGui::IsItemHovered();

	ImGui::SameLine( 0.0f, spacing );
	if( EditorIcons::Button( "Pause", EditorIcon::Pause, bPaused ? "Resume: let the game run again" : "Pause: hold the game where it is", bPaused, !bStopped ) )
	{
		if( bPaused )
		{
			session.Play();
		}
		else
		{
			session.Pause();
		}
	}
	bOver |= ImGui::IsItemHovered( ImGuiHoveredFlags_AllowWhenDisabled );

	ImGui::SameLine( 0.0f, spacing );
	if( EditorIcons::Button( "Step", EditorIcon::Step, "Step: advance the paused game by 1/60 s", false, bPaused ) )
	{
		session.Editor_Step();
	}
	bOver |= ImGui::IsItemHovered( ImGuiHoveredFlags_AllowWhenDisabled );

	PopToolbarStyle();
	return bOver;
}
bool LevelEditor::DropToSurface( u64 id )
{
	Level*  level  = GetLevel();
	Entity* entity = level != nullptr ? level->FindEntity( id ) : nullptr;
	return entity != nullptr && DropToSurface( *entity );
}

bool LevelEditor::DropToSurface( Entity& entity )
{
	BoundingBox bounds;
	if( const ModelComponent* model = entity.GetComponent<ModelComponent>() )
	{
		bounds.Add( model->GetWorldBoundingBox() );
	}
	if( bounds.IsEmpty() )
	{
		bounds.Add( entity.GetPosition() );
	}

	// Note: The ray starts just under the entity's model, so it doesn't hit that model
	constexpr float kBelow       = 0.001f;
	constexpr float kMaxDrop     = 1000.0f;
	const Vec3      center       = bounds.GetCenter();
	const Vec3      bottomCenter = Vec3( center.x, bounds.min.y, center.z );
	SceneRayHit     hit;
	if( !App::GetRenderer().RaycastWorld( Ray( bottomCenter + Vec3::V_Down * Scalar( kBelow ), Vec3::V_Down ), kMaxDrop, hit ) )
		return false;

	entity.SetPosition( entity.GetPosition() + Vec3::V_Down * Scalar( hit.hit.distance + kBelow ) );
	return true;
}

void LevelEditor::DrawSaveAsPopup()
{
	constexpr const char* kSaveAsPopup = "Save Level As";
	if( m_bSaveAsRequested )
	{
		m_bSaveAsRequested = false;
		m_SaveAsName[0]    = '\0';
		ImGui::OpenPopup( kSaveAsPopup );
	}

	if( ImGui::BeginPopupModal( kSaveAsPopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		if( DrawNamePrompt( "Save", m_SaveAsName, sizeof( m_SaveAsName ) ) )
		{
			SaveLevelAs( m_SaveAsName );
		}

		ImGui::EndPopup();
	}
}

void LevelEditor::DrawRenamePopup()
{
	constexpr const char* kRenamePopup = "Rename Entity";
	if( m_bRenameRequested )
	{
		m_bRenameRequested = false;
		ImGui::OpenPopup( kRenamePopup );
	}

	if( ImGui::BeginPopupModal( kRenamePopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
	{
		if( DrawNamePrompt( "Rename", m_RenameName, sizeof( m_RenameName ) ) )
		{
			Entity* entity = GetLevel() != nullptr ? GetLevel()->FindEntity( m_RenameEntityId ) : nullptr;
			if( entity != nullptr )
			{
				entity->SetName( m_RenameName );
			}
		}

		ImGui::EndPopup();
	}
}

void LevelEditor::DrawHierarchy()
{
	const float displayScale = GetDisplayScale();
	ImGui::SetNextWindowPos( ImVec2( 10.0f * displayScale, GetMenuBarHeight() + 10.0f * displayScale ), ImGuiCond_FirstUseEver );
	ImGui::SetNextWindowSize( ImVec2( 260.0f * displayScale, 300.0f * displayScale ), ImGuiCond_FirstUseEver );

	if( ImGui::Begin( kHierarchyWindow ) )
	{
		DrawEntityList();
		DrawRenamePopup();
	}
	ImGui::End();
}

void LevelEditor::DrawEntityList()
{
	const Level* level = GetLevel();
	if( level == nullptr )
		return;

	ImGui::Text( "Level: %s", level->IsNew() ? "New" : std::string( level->GetName() ).c_str() );
	ImGui::Separator();

	// Note: The action is done after the loop, as it changes the list that the loop goes over
	EntityAction action   = EntityAction::None;
	u64          actionId = 0;

	const Entity* selectedEntity = GetSelectedEntity();
	for( const unique<Entity>& entity : level->GetEntities() )
	{
		if( entity == nullptr )
			continue;

		ImGui::PushID( static_cast<int>( entity->GetId() ) );
		if( ImGui::Selectable( std::string( entity->GetName() ).c_str(), entity.get() == selectedEntity ) )
		{
			SelectEntity( entity.get() );
		}

		if( ImGui::BeginPopupContextItem() )
		{
			SelectEntity( entity.get() );

			action   = DrawEntityMenu( *entity );
			actionId = entity->GetId();
			ImGui::EndPopup();
		}
		ImGui::PopID();
	}

	if( ImGui::BeginPopupContextWindow( "HierarchyContextMenu", kEmptySpaceContextMenu ) )
	{
		if( ImGui::MenuItem( "Create Entity" ) )
		{
			CreateEntity( "Entity" );
		}

		ImGui::EndPopup();
	}

	if( action == EntityAction::Clone )
	{
		CloneEntity( actionId );
	}
	else if( action == EntityAction::Delete )
	{
		DeleteEntity( actionId );
	}
	else if( action == EntityAction::Drop && !DropToSurface( actionId ) )
	{
		GAIA_WARN( "Level Editor: nothing below entity {} to drop it on", actionId );
	}
}

LevelEditor::EntityAction LevelEditor::DrawEntityMenu( const Entity& entity )
{
	EntityAction action = EntityAction::None;
	if( ImGui::MenuItem( "Rename..." ) )
	{
		m_RenameEntityId   = entity.GetId();
		m_bRenameRequested = true;

		const std::string name( entity.GetName() );
		std::strncpy( m_RenameName, name.c_str(), sizeof( m_RenameName ) - 1 );
	}
	if( ImGui::MenuItem( "Clone" ) )
	{
		action = EntityAction::Clone;
	}
	if( ImGui::MenuItem( "Drop to Surface" ) )
	{
		action = EntityAction::Drop;
	}
	if( ImGui::MenuItem( "Delete" ) )
	{
		action = EntityAction::Delete;
	}
	return action;
}

void LevelEditor::DrawInspector()
{
	const float displayScale = GetDisplayScale();
	ImGui::SetNextWindowPos( ImVec2( 10.0f * displayScale, GetMenuBarHeight() + 320.0f * displayScale ), ImGuiCond_FirstUseEver );
	ImGui::SetNextWindowSize( ImVec2( 260.0f * displayScale, 500.0f * displayScale ), ImGuiCond_FirstUseEver );

	if( ImGui::Begin( kInspectorWindow ) )
	{
		DrawSelectedEntity();
	}
	ImGui::End();
}

void LevelEditor::DrawSelectedEntity()
{
	Entity* entity = GetSelectedEntity();
	if( entity == nullptr )
	{
		ImGui::TextDisabled( "No entity selected" );
		return;
	}

	DrawEntityProperties( *entity );
	DrawComponents( *entity );

	if( ImGui::BeginPopupContextWindow( "InspectorContextMenu", kEmptySpaceContextMenu ) )
	{
		if( ImGui::BeginMenu( "Add Component" ) )
		{
			DrawAddComponentMenu( *entity );
			ImGui::EndMenu();
		}

		ImGui::EndPopup();
	}
}

void LevelEditor::DrawComponents( Entity& entity )
{
	// Note: Removed after the loop, as that changes the list that the loop goes over
	Component* componentToRemove = nullptr;

	int componentIndex = 0;
	for( const shared<Component>& component : entity.GetComponents() )
	{
		if( component == nullptr )
			continue;

		ImGui::PushID( componentIndex++ );

		PushGrayHeaders();
		const bool bOpen = ImGui::CollapsingHeader( component->GetTypeInfo().Name, ImGuiTreeNodeFlags_DefaultOpen );
		PopGrayHeaders();

		if( ImGui::BeginPopupContextItem() )
		{
			if( ImGui::MenuItem( "Remove Component" ) )
			{
				componentToRemove = component.get();
			}

			ImGui::EndPopup();
		}

		if( bOpen )
		{
			component->Editor_DrawInspector();
		}

		ImGui::PopID();
	}

	if( componentToRemove != nullptr )
	{
		entity.RemoveComponent( componentToRemove );
	}
}

void LevelEditor::DrawAddComponentMenu( Entity& entity )
{
	for( const std::string& typeName : ComponentFactory::Editor_GetRegisteredTypeNames() )
	{
		if( ImGui::MenuItem( typeName.c_str(), nullptr, false, entity.Editor_CanAddComponent( typeName ) ) )
		{
			entity.Editor_AddComponentByName( typeName );
		}
	}
}

void LevelEditor::DrawEntityProperties( Entity& entity )
{
	std::string name( entity.GetName() );
	if( Inspector::EditString( "Name", name ) )
	{
		entity.SetName( name );
	}

	ImGui::Separator();

	ScaledTransform transform = entity.GetTransform();

	if( entity.GetId() != m_AnglesEntityId )
	{
		m_AnglesEntityId = entity.GetId();
		m_Angles         = Inspector::ShownAngles();
	}

	bool bTransformChanged = Inspector::EditVec3( "Position", transform.position );
	bTransformChanged |= Inspector::EditRotation( "Rotation", transform.rotation, m_Angles );
	bTransformChanged |= Inspector::EditVec3( "Scale", transform.scale, 0.01f );

	if( bTransformChanged )
	{
		entity.SetTransform( transform );
	}
}
