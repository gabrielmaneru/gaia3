#pragma once

#include <math/matrix.h>
#include <math/transform.h>
#include <math/vector.h>

// Note: Selection shows no handles on the selected entity
enum class GizmoMode
{
	Selection,
	Translate,
	Rotate,
	Scale
};

// Note: The axes the gizmo's handles follow. World uses the level's axes, Local the entity's own rotation, so
// translating along a local X moves the entity towards its own right. Scale always follows the entity's own axes
enum class GizmoSpace
{
	World,
	Local
};

// Note: Returns transform with only the part the mode edits taken from gizmoMatrix, the rest is kept as it was
Transform ApplyGizmoMatrix( GizmoMode mode, const Transform& transform, const Matrix44& gizmoMatrix );

// Note: The translate, rotate and scale handles drawn over the Viewport, and the Gizmo menu that picks them. The only
// part of the editor that knows ImGuizmo draws them
class EditorGizmo
{
public:
	explicit EditorGizmo( GizmoMode mode = GizmoMode::Selection, GizmoSpace space = GizmoSpace::World );

	GizmoMode GetMode() const { return m_Mode; }
	void      SetMode( GizmoMode mode ) { m_Mode = mode; }

	GizmoSpace GetSpace() const { return m_Space; }
	void       SetSpace( GizmoSpace space ) { m_Space = space; }

	// Note: True while a handle is being dragged, the mouse then belongs to the gizmo rather than the game
	bool IsInUse() const { return m_bInUse; }

	// Note: True while the mouse is over a handle, a click there grabs it rather than picking what is behind
	bool IsOver() const { return m_bOver; }

	// Note: Grows the handles for the display scale, once ImGui exists
	void ScaleStyle( float displayScale );

	// Note: Starts the frame's gizmo, after ImGui::NewFrame. Handles are drawn over the whole window unless
	// UseCurrentWindow is called before Manipulate
	void BeginFrame();
	void UseCurrentWindow();

	// Note: Draws the handles for transform over the area at position and size, seen through view and projection.
	// Returns true when they moved it, transform then holds the result. Nothing is drawn in Selection mode
	bool Manipulate( Vec2 position, Vec2 size, const Matrix44& view, const Matrix44& projection, Transform& transform );

	// Note: The Gizmo menu of the main menu bar, with the modes and the spaces
	void DrawMenu();

	// Note: The same choices as a dropdown showing the current ones, for floating over the Viewport. True while the
	// mouse is over it, so a click there doesn't reach what is behind
	bool DrawDropdown();

	static const char* GetModeName( GizmoMode mode );
	static const char* GetSpaceName( GizmoSpace space );

private:
	// Note: The modes, then the spaces, as menu items
	void DrawMenuItems();

	GizmoMode  m_Mode   = GizmoMode::Selection;
	GizmoSpace m_Space  = GizmoSpace::World;
	bool       m_bInUse = false;
	bool       m_bOver  = false;
};
