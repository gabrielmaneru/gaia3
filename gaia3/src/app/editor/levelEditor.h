#pragma once

#include <app/editor/editorIcons.h>
#include <app/editor/editorShell.h>
#include <app/editor/inspector.h>
#include <core/physics/physicsWorld.h>

#include <string_view>
#include <vector>

class Entity;
class Renderable;
class Level;

class LevelEditor : public EditorShell
{
public:
	explicit LevelEditor( const EditorConfig& config = {} );

	bool StartsPlaying() const override { return false; }

	Level*  GetLevel() const;
	Entity* GetSelectedEntity() const;
	void    SelectEntity( const Entity* entity );

	void NewLevel();
	bool OpenLevel( std::string_view levelName );
	bool SaveLevel();
	bool SaveLevelAs( std::string_view fileName );

	Entity* CreateEntity( std::string_view name );
	Entity* CloneEntity( u64 id );
	bool    DeleteEntity( u64 id );

	// Note: Moves the entity down until its model rests on the first model below. Uses Renderer::RaycastWorld, with the tree of the last frame.
	// Returns false when there is nothing below
	bool        DropToSurface( u64 id );
	static bool DropToSurface( Entity& entity );

	struct EntityIcon
	{
		Entity*    entity = nullptr;
		EditorIcon icon   = EditorIcon::Sun;
		Vec2       pixel;
	};

	// Note: The icons of the lights and cameras without a model, for an image of that size and in pixels from its top left. The nearest icon goes
	// last. There are none while the game plays, so it looks like it does without the editor
	std::vector<EntityIcon> FindEntityIcons( rect size ) const;

	// Note: The nearest entity whose icon is at pixel, or null when there is none
	Entity* FindEntityIconAt( Vec2 pixel, rect size ) const;

	// Note: Null when no entity of the level has the renderable
	const Entity* FindEntityOf( const Renderable* renderable ) const;

protected:
	void DrawMenus() override;
	void DrawPanels() override;
	void BuildDockLayout( u32& viewportNode ) override;
	bool GetGizmoTarget( ScaledTransform& outTransform ) const override;
	void SetGizmoTarget( const ScaledTransform& transform ) override;

	void OnViewportPicked( const PickResult& result, Vec2 pixel ) override;
	bool DrawViewportOverlay( Vec2 position, Vec2 size ) override;
	void DrawViewportMarks( ImDrawList* drawList, Vec2 position, Vec2 size ) override;

private:
	// Note: The middle of the buttons is at centerX on the screen. Returns true while the mouse is over them
	bool DrawPlayButtons( float centerX, float top );
	void DrawFloatingPlayBar();
	void DrawLevelMenu();
	void DrawPhysicsMenu();

	// Note: Draws what the Physics menu has enabled. Unless the game plays, also draws the collider of the selected entity to help fitting it
	void DrawPhysics();
	void DrawSaveAsPopup();
	void DrawRenamePopup();
	void DrawHierarchy();
	void DrawEntityList();

	// Note: What was chosen in the menu of an entity. It is done after the list is drawn
	enum class EntityAction
	{
		None,
		Clone,
		Drop,
		Delete
	};
	EntityAction DrawEntityMenu( const Entity& entity );

	void DrawInspector();
	void DrawSelectedEntity();
	void DrawEntityProperties( Entity& entity );
	void DrawComponents( Entity& entity );
	void DrawAddComponentMenu( Entity& entity );

	bool m_bSaveAsRequested = false;
	bool m_bRenameRequested = false;
	char m_SaveAsName[128]  = {};
	char m_RenameName[128]  = {};
	u64  m_SelectedEntityId = 0;
	u64  m_RenameEntityId   = 0;

	PhysicsDrawSettings m_PhysicsDraw;

	// Note: The entity that the angles in the inspector belong to
	u64                    m_AnglesEntityId = 0;
	Inspector::ShownAngles m_Angles;
};
