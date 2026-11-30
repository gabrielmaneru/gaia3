#pragma once

#include <core/types.h>
#include <editor/debugDraw.h>
#include <editor/editorGizmo.h>
#include <math/transform.h>
#include <math/vector.h>

#include <string_view>

struct PickResult;

struct EditorConfig
{
	bool enabled = false;

	// Note: Floating mode is only used for testing for now
	bool docked = false;

	GizmoMode  gizmoMode  = GizmoMode::Selection;
	GizmoSpace gizmoSpace = GizmoSpace::World;
};

// What every editor shares: ImGui with the editor style, the dock space, the Viewport showing the render target,
// the gizmo and the Gizmo and Settings menus. Editors derive from it and fill in the virtual hooks below
class EditorShell
{
public:
	static constexpr const char* kViewportWindow = "Viewport";

	explicit EditorShell( const EditorConfig& config = {} );
	virtual ~EditorShell() = default;

	bool Init( std::string_view commonPath );
	void Draw();
	void Shutdown();

	// Note: While true, Input stops reporting the mouse or keyboard to the game
	bool WantsMouse() const;
	bool WantsKeyboard() const;

	// Note: When true, the game shows inside the Viewport window instead of the full window
	bool DisplaysRenderTarget() const { return m_Config.docked; }
	rect GetViewportSize() const { return m_ViewportSize; }

	EditorGizmo&       GetGizmo() { return m_Gizmo; }
	const EditorGizmo& GetGizmo() const { return m_Gizmo; }

	// Note: Code outside the editor uses the debugDraw functions instead
	EditorDebugDraw& GetDebugDraw() { return m_DebugDraw; }

protected:
	// Menus of the main menu bar shown before the Gizmo and Settings menus, and anything they open, like popups
	virtual void DrawMenus() {}

	// The editor's own windows, drawn after the Viewport. Debug shapes logged here are drawn this frame
	virtual void DrawPanels() {}

	// Docks the editor's windows once, when the layout is built. viewportNode starts as the whole dock space, an
	// editor splits panels off it and the Viewport takes what remains. Node ids are ImGuiID values
	virtual void BuildDockLayout( u32& viewportNode ) {}

	// The transform the gizmo moves, false when there is nothing to move
	virtual bool GetGizmoTarget( Transform& outTransform ) const { return false; }
	virtual void SetGizmoTarget( const Transform& transform ) {}

	// A left click in the Viewport, away from the gizmo's handles, landed on result, which holds no renderable
	// for empty space. pixel is where, in the render target's pixels from its top left
	virtual void OnViewportPicked( const PickResult& result, Vec2 pixel ) {}

	// Draws ImGui widgets floating over the Viewport's image, at position and size in screen pixels, like toolbar
	// buttons. Returns true while the mouse is over them, so a click there neither picks nor reaches the game
	virtual bool DrawViewportOverlay( Vec2 position, Vec2 size ) { return false; }

	// False for editors that show the gizmo's choices elsewhere, like a dropdown over the Viewport
	virtual bool ShowsGizmoMenu() const { return true; }

	float GetDisplayScale() const { return m_DisplayScale; }

	// Note: True once the name is confirmed
	static bool DrawNamePrompt( const char* confirmLabel, char* name, u64 nameSize );

private:
	void DrawMenuBar();
	void DrawRenderSettings();
	void DrawShadowSettings();
	void DrawCameraSettings();
	void DrawDockSpace();
	void DrawViewport();
	void DrawGizmo( Vec2 position, Vec2 size );

	void RenderDebugDraw();

	EditorConfig    m_Config;
	EditorGizmo     m_Gizmo;
	EditorDebugDraw m_DebugDraw;
	bool            m_bDockLayoutPending = true;
	bool            m_bViewportHovered   = false;
	bool            m_bGameHoldsMouse    = false;
	float           m_DisplayScale       = 1.0f;
	rect            m_ViewportSize       = { 1, 1 };
};
