#pragma once

#include <math/matrix.h>
#include <math/scaledTransform.h>
#include <math/vector.h>

// Note: Selection shows no handles
enum class GizmoMode
{
	Selection,
	Translate,
	Rotate,
	Scale
};

// Note: Scale always follows the entity's own axes
enum class GizmoSpace
{
	World,
	Local
};

// Note: Only the part the mode edits is taken from gizmoMatrix
ScaledTransform ApplyGizmoMatrix( GizmoMode mode, const ScaledTransform& transform, const Matrix44& gizmoMatrix );

// The translate, rotate and scale handles over the Viewport, the only part of the editor that knows ImGuizmo
class EditorGizmo
{
public:
	explicit EditorGizmo( GizmoMode mode = GizmoMode::Selection, GizmoSpace space = GizmoSpace::World );

	GizmoMode GetMode() const { return m_Mode; }
	void      SetMode( GizmoMode mode ) { m_Mode = mode; }

	GizmoSpace GetSpace() const { return m_Space; }
	void       SetSpace( GizmoSpace space ) { m_Space = space; }

	// Note: While dragging, the mouse belongs to the gizmo rather than the game
	bool IsInUse() const { return m_bInUse; }

	// Note: While hovering a handle a click grabs it rather than picking what is behind
	bool IsOver() const { return m_bOver; }

	void ScaleStyle( float displayScale );

	// Note: After ImGui::NewFrame, handles cover the whole window unless UseCurrentWindow is called first
	void BeginFrame();
	void UseCurrentWindow();

	// Note: True when the handles moved transform. Nothing is drawn in Selection mode
	bool Manipulate( Vec2 position, Vec2 size, const Matrix44& view, const Matrix44& projection, ScaledTransform& transform );

	void DrawMenu();

	// Note: The mode and space choices without a menu around them, like inside a window
	void DrawMenuItems();

	// Note: A button for each mode, then one that switches the space. True while hovered, so a click there doesn't reach
	// what is behind. bShowKeys adds Q, W, E and R to the tooltips, for editors that have those keys
	bool DrawButtons( bool bShowKeys = false );

	static const char* GetModeName( GizmoMode mode );
	static const char* GetSpaceName( GizmoSpace space );

private:
	// Note: ImGuizmo scales one axis or all three, these squares between two axes scale both
	bool ManipulateScalePlanes( Vec2 position, Vec2 size, const Matrix44& view, const Matrix44& projection, ScaledTransform& transform );

	GizmoMode  m_Mode   = GizmoMode::Selection;
	GizmoSpace m_Space  = GizmoSpace::World;
	bool       m_bInUse = false;
	bool       m_bOver  = false;

	// Note: False over the whole window, where there is no current ImGui window to draw in
	bool m_bUsesWindow = false;

	// Note: The axis the dragged square leaves alone, -1 while none is
	int   m_ScalePlane = -1;
	Vec3  m_ScaleStart;
	float m_ScaleFrom = 1.0f;
};
