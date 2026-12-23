#pragma once

#include <app/editor/editorGizmo.h>
#include <core/editor/debugDraw.h>
#include <core/gfx/shader.h>
#include <core/math/scaledTransform.h>
#include <core/math/vector.h>
#include <core/system/resourceRef.h>
#include <core/system/types.h>

#include <string_view>

struct ImDrawList;
struct PickResult;

struct EditorConfig
{
	bool enabled = false;

	// Note: Floating shows the game in the whole window, with the menu bar and the editor's windows over it
	bool docked = false;

	GizmoMode  gizmoMode  = GizmoMode::Selection;
	GizmoSpace gizmoSpace = GizmoSpace::World;
};

// What every editor shares: ImGui with the editor style, the menu bar, the dock space, the Viewport showing the render
// target, the gizmo and the Settings menu. Editors derive from it and fill in the virtual hooks below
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

	// False for editors where the game waits until the user plays it
	virtual bool StartsPlaying() const { return true; }

	EditorGizmo&       GetGizmo() { return m_Gizmo; }
	const EditorGizmo& GetGizmo() const { return m_Gizmo; }

	// Note: The name's field and buttons, inside a popup. True once the name is confirmed
	static bool DrawNamePrompt( const char* confirmLabel, char* name, u64 nameSize );

protected:
	// The menus of the menu bar, in order. An editor that overrides it draws the ones it wants, these two included
	virtual void DrawMenus();
	void         DrawGizmoMenu() { m_Gizmo.DrawMenu(); }
	void         DrawSettingsMenu();

	// The editor's own windows, drawn after the Viewport. Debug shapes logged here are drawn this frame
	virtual void DrawPanels() {}

	// Docks the editor's windows once, when the layout is built. viewportNode starts as the whole dock space, an
	// editor splits panels off it and the Viewport takes what remains. Node ids are ImGuiID values
	virtual void BuildDockLayout( u32& viewportNode ) {}

	// The transform the gizmo moves, false when there is nothing to move
	virtual bool GetGizmoTarget( ScaledTransform& outTransform ) const { return false; }
	virtual void SetGizmoTarget( const ScaledTransform& transform ) {}

	// A left click in the Viewport, away from the gizmo's handles, landed on result, which holds no renderable
	// for empty space. pixel is where, in the render target's pixels from its top left
	virtual void OnViewportPicked( const PickResult& result, Vec2 pixel ) {}

	// True for editors that select with a rectangle dragged in the Viewport. Clicks are then picked when the
	// button is released without dragging, so a drag never picks first
	virtual bool AllowsBoxSelect() const { return false; }

	// A rectangle was dragged in the Viewport, from and to in the render target's pixels from its top left
	virtual void OnViewportBoxSelected( Vec2 from, Vec2 to ) {}

	// A right click in the Viewport, released without turning the camera, like for a context menu. pixel is where in
	// the render target's pixels from its top left, screen where on screen
	virtual void OnViewportContextClicked( Vec2 pixel, Vec2 screen ) {}

	// Draws ImGui widgets floating over the Viewport's image, at position and size in screen pixels, like toolbar
	// buttons. Returns true while the mouse is over them, so a click there neither picks nor reaches the game
	virtual bool DrawViewportOverlay( Vec2 position, Vec2 size ) { return false; }

	// Draws marks over the scene but under the gizmo and any window, at position and size in screen pixels. The whole
	// window without a Viewport
	virtual void DrawViewportMarks( ImDrawList* drawList, Vec2 position, Vec2 size ) {}

	float GetDisplayScale() const { return m_DisplayScale; }

	// Note: Where floating windows start, below the menu bar
	float GetMenuBarHeight() const { return m_MenuBarHeight; }

private:
	void DrawMenuBar();
	void DrawRenderSettings();
	void DrawShadowSettings();
	void DrawCameraSettings();
	void DrawDockSpace();
	void DrawViewport();
	void DrawGizmo( Vec2 position, Vec2 size );

	// Note: position and size are the Viewport's image on screen, screen a point there
	Vec2 ToTargetPixel( Vec2 position, Vec2 size, Vec2 screen ) const;
	void PickAt( Vec2 position, Vec2 size, Vec2 screen );

	// Note: Follows a press that may become a rectangle
	void UpdateBoxSelect( Vec2 position, Vec2 size );

	// Note: Follows a right press that may stay a click
	void UpdateContextClick( Vec2 position, Vec2 size );

	void RenderDebugDraw();

	EditorConfig        m_Config;
	EditorGizmo         m_Gizmo;
	EditorDebugDraw     m_DebugDraw;
	ResourceRef<Shader> m_DebugDrawShader{ "debugDraw" };
	bool                m_bDockLayoutPending = true;
	bool                m_bViewportHovered   = false;
	bool                m_bGameHoldsMouse    = false;
	bool                m_bBoxPressed        = false;
	bool                m_bBoxDragged        = false;
	Vec2                m_BoxStart;
	bool                m_bContextPressed = false;
	Vec2                m_ContextStart;
	float               m_DisplayScale  = 1.0f;
	float               m_MenuBarHeight = 0.0f;
	rect                m_ViewportSize  = { 1, 1 };
};
