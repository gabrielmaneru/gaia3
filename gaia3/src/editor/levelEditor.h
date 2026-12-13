#pragma once

#include <editor/editorIcons.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <math/quaternion.h>

#include <string_view>
#include <vector>

class Entity;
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

	// Note: Moves it down until the bottom of what it draws rests on what is below, found with a CPU raycast through the
	// renderer's tree as last updated. False when nothing is below
	bool        DropToSurface( u64 id );
	static bool DropToSurface( Entity& entity );

	struct EntityIcon
	{
		Entity*    entity = nullptr;
		EditorIcon icon   = EditorIcon::Sun;
		Vec2       pixel;
	};

	// Note: Where the lights and cameras without a model show in an image of that size, from its top left, the nearest
	// last. Empty while the game plays, so it looks as it will without the editor
	std::vector<EntityIcon> FindEntityIcons( rect size ) const;

	// Note: The nearest one drawn over pixel, null without one
	Entity* FindEntityIconAt( Vec2 pixel, rect size ) const;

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
	// Note: Centered at centerX on screen. True while the mouse is over the buttons
	bool DrawPlayButtons( float centerX, float top );
	void DrawFloatingPlayBar();
	void DrawPhysicsMenu();

	// Note: What the Physics menu shows, and the selected entity's collider unless the game plays, to fit it by eye
	void DrawPhysics();
	void DrawSaveAsPopup();
	void DrawRenamePopup();
	void DrawHierarchy();
	void DrawInspector();
	void DrawEntityProperties( Entity& entity );

	bool m_bSaveAsRequested = false;
	bool m_bRenameRequested = false;
	char m_SaveAsName[128]  = {};
	char m_RenameName[128]  = {};
	u64  m_SelectedEntityId = 0;
	u64  m_RenameEntityId   = 0;

	PhysicsDrawSettings m_PhysicsDraw;

	// Note: Euler angles are kept between frames, reading them back from the rotation makes them jump while dragging
	u64  m_EulerEntityId = 0;
	Quat m_EulerSource;
	Vec3 m_EulerAngles;
};
