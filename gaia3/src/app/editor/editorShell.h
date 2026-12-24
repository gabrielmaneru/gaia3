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

	// Note: When it is false, the game covers the whole window, with the menu bar and the editor's windows over it
	bool docked = false;

	GizmoMode  gizmoMode  = GizmoMode::Selection;
	GizmoSpace gizmoSpace = GizmoSpace::World;
};

// The parts that all the editors share: ImGui with the editor's style, the menu bar, the dock space, the Viewport with the render target, the
// gizmo and the Settings menu. An editor derives from it and overrides the virtual functions
class EditorShell
{
public:
	static constexpr const char* kViewportWindow = "Viewport";

	explicit EditorShell( const EditorConfig& config = {} );
	virtual ~EditorShell() = default;

	bool Init( std::string_view commonPath );
	void Draw();
	void Shutdown();

	// Note: While it is true, Input doesn't give the mouse or the keyboard to the game
	bool WantsMouse() const;
	bool WantsKeyboard() const;

	// Note: When it is true, the game is shown in the Viewport panel instead of the whole window
	bool DisplaysRenderTarget() const { return m_Config.docked; }
	rect GetViewportSize() const { return m_ViewportSize; }

	// False for editors where the game waits until the user presses Play
	virtual bool StartsPlaying() const { return true; }

	EditorGizmo&       GetGizmo() { return m_Gizmo; }
	const EditorGizmo& GetGizmo() const { return m_Gizmo; }

	// Note: Draws a text field and its buttons, inside a popup. Returns true when the name is confirmed
	static bool DrawNamePrompt( const char* confirmLabel, char* name, u64 nameSize );

protected:
	// Draws the menus of the menu bar, in order. An editor that overrides it has to draw these ones too if it wants them
	virtual void DrawMenus();
	void         DrawGizmoMenu() { m_Gizmo.DrawMenu(); }
	void         DrawSettingsMenu();

	// Draws the editor's own windows, after the Viewport. Debug shapes added here are drawn in this frame
	virtual void DrawPanels() {}

	// Docks the editor's windows, once when the layout is made. viewportNode starts as the whole dock space. An editor splits parts of it for
	// its panels, and the Viewport gets what is left. The ids of the nodes are ImGuiID values
	virtual void BuildDockLayout( u32& viewportNode ) {}

	// Gives the transform that the gizmo moves. Returns false when there is nothing to move
	virtual bool GetGizmoTarget( ScaledTransform& outTransform ) const { return false; }
	virtual void SetGizmoTarget( const ScaledTransform& transform ) {}

	// Called for a left click in the Viewport that isn't on the gizmo. result has no renderable when the click was on empty space. pixel is in
	// the render target, from its top left
	virtual void OnViewportPicked( const PickResult& result, Vec2 pixel ) {}

	// True for editors that select with a rectangle dragged in the Viewport. Then a click only selects when the button is released without
	// dragging
	virtual bool AllowsBoxSelect() const { return false; }

	// Called when a rectangle was dragged in the Viewport. from and to are pixels in the render target, from its top left
	virtual void OnViewportBoxSelected( Vec2 from, Vec2 to ) {}

	// Called for a right click in the Viewport that didn't turn the camera, like to open a context menu. pixel is in the render target, from its
	// top left, and screen is on the screen
	virtual void OnViewportContextClicked( Vec2 pixel, Vec2 screen ) {}

	// Draws ImGui widgets over the image of the Viewport, like the buttons of a toolbar. position and size are in pixels of the screen. Returns
	// true while the mouse is over them, so a click there doesn't select anything or reach the game
	virtual bool DrawViewportOverlay( Vec2 position, Vec2 size ) { return false; }

	// Draws marks over the scene, but under the gizmo and the windows. position and size are in pixels of the screen, and cover the whole window
	// when there is no Viewport panel
	virtual void DrawViewportMarks( ImDrawList* drawList, Vec2 position, Vec2 size ) {}

	float GetDisplayScale() const { return m_DisplayScale; }

	// Note: Floating windows start below the menu bar
	float GetMenuBarHeight() const { return m_MenuBarHeight; }

private:
	void DrawMenuBar();
	void DrawRenderSettings();
	void DrawShadowSettings();
	void DrawCameraSettings();
	void DrawDockSpace();
	void DrawViewport();
	void DrawGizmo( Vec2 position, Vec2 size );

	// Note: position and size are the image of the Viewport on the screen, and screen is a point on the screen
	Vec2 ToTargetPixel( Vec2 position, Vec2 size, Vec2 screen ) const;
	void PickAt( Vec2 position, Vec2 size, Vec2 screen );

	// Note: Follows a left press that can become a rectangle
	void UpdateBoxSelect( Vec2 position, Vec2 size );

	// Note: Follows a right press that can end as a click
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
