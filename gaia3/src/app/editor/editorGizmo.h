#pragma once

#include <core/math/matrix.h>
#include <core/math/scaledTransform.h>
#include <core/math/vector.h>

// Note: Selection doesn't show any handles
enum class GizmoMode
{
	Selection,
	Translate,
	Rotate,
	Scale
};

// Note: Scale always uses the entity's own axes
enum class GizmoSpace
{
	World,
	Local
};

// Note: Only takes from gizmoMatrix the part that the mode edits
ScaledTransform ApplyGizmoMatrix( GizmoMode mode, const ScaledTransform& transform, const Matrix44& gizmoMatrix );

// The handles over the Viewport that move, rotate and scale. Only this class uses ImGuizmo
class EditorGizmo
{
public:
	explicit EditorGizmo( GizmoMode mode = GizmoMode::Selection, GizmoSpace space = GizmoSpace::World );

	GizmoMode GetMode() const { return m_Mode; }
	void      SetMode( GizmoMode mode ) { m_Mode = mode; }

	GizmoSpace GetSpace() const { return m_Space; }
	void       SetSpace( GizmoSpace space ) { m_Space = space; }

	// Note: While a handle is dragged, the game doesn't get the mouse
	bool IsInUse() const { return m_bInUse; }

	// Note: While the mouse is over a handle, a click grabs it and doesn't select what is behind
	bool IsOver() const { return m_bOver; }

	void ScaleStyle( float displayScale );

	// Note: Call it after ImGui::NewFrame. The handles cover the whole window unless UseCurrentWindow is called first
	void BeginFrame();
	void UseCurrentWindow();

	// Note: Returns true when the handles changed transform. Draws nothing in Selection mode
	bool Manipulate( Vec2 position, Vec2 size, const Matrix44& view, const Matrix44& projection, ScaledTransform& transform );

	// Note: The menu items to choose the mode and the space
	void DrawMenu();

	// Note: A button for each mode, and one that changes the space. Returns true while the mouse is over them, so a click doesn't select what is
	// behind. bShowKeys adds Q, W, E and R to the tooltips, for the editors that use those keys
	bool DrawButtons( bool bShowKeys = false );

	static const char* GetModeName( GizmoMode mode );
	static const char* GetSpaceName( GizmoSpace space );

private:
	// Note: ImGuizmo scales one axis or all three. These squares scale two axes
	bool ManipulateScalePlanes( Vec2 position, Vec2 size, const Matrix44& view, const Matrix44& projection, ScaledTransform& transform );

	GizmoMode  m_Mode   = GizmoMode::Selection;
	GizmoSpace m_Space  = GizmoSpace::World;
	bool       m_bInUse = false;
	bool       m_bOver  = false;

	// Note: False when the handles cover the whole window, as then there is no current ImGui window
	bool m_bUsesWindow = false;

	// Note: The axis that the dragged square doesn't change, or -1 when no square is dragged
	int   m_ScalePlane = -1;
	Vec3  m_ScaleStart;
	float m_ScaleFrom = 1.0f;
};
