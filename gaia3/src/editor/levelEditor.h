#pragma once

#include <editor/editorShell.h>
#include <math/quaternion.h>

#include <string_view>

class Entity;
class Level;

class LevelEditor : public EditorShell
{
public:
	explicit LevelEditor( const EditorConfig& config = {} );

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

protected:
	void DrawMenus() override;
	void DrawPanels() override;
	void BuildDockLayout( u32& viewportNode ) override;
	bool GetGizmoTarget( Transform& outTransform ) const override;
	void SetGizmoTarget( const Transform& transform ) override;

	void OnViewportPicked( const PickResult& result, Vec2 pixel ) override;

private:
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

	// Note: Euler angles are kept between frames, reading them back from the rotation makes them jump while dragging
	u64  m_EulerEntityId = 0;
	Quat m_EulerSource;
	Vec3 m_EulerAngles;
};
