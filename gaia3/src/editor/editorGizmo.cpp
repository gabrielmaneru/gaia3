#include "editorGizmo.h"

#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>

#include <imgui.h>
#include <ImGuizmo.h>

#include <cmath>
#include <string>

namespace
{
struct GizmoModeItem
{
	const char* label;
	GizmoMode   mode;
};

constexpr GizmoModeItem kGizmoModeItems[] = {
    { "Selection", GizmoMode::Selection },
    { "Translate", GizmoMode::Translate },
    { "Rotate", GizmoMode::Rotate },
    { "Scale", GizmoMode::Scale },
};

struct GizmoSpaceItem
{
	const char* label;
	GizmoSpace  space;
};

constexpr GizmoSpaceItem kGizmoSpaceItems[] = {
    { "World", GizmoSpace::World },
    { "Local", GizmoSpace::Local },
};

ImGuizmo::OPERATION ToGizmoOperation( GizmoMode mode )
{
	switch( mode )
	{
	case GizmoMode::Rotate:
		return ImGuizmo::ROTATE;
	case GizmoMode::Scale:
		return ImGuizmo::SCALE;
	default:
		return ImGuizmo::TRANSLATE;
	}
}

ImGuizmo::MODE ToGizmoSpace( GizmoSpace space )
{
	switch( space )
	{
	case GizmoSpace::Local:
		return ImGuizmo::LOCAL;
	default:
		return ImGuizmo::WORLD;
	}
}

Vec3 GetMatrixAxis( const Matrix44& matrix, int axis )
{
	const Vec4& column = matrix.col[axis];
	return Vec3( column.x, column.y, column.z );
}
} // namespace

Transform ApplyGizmoMatrix( GizmoMode mode, const Transform& transform, const Matrix44& gizmoMatrix )
{
	const Vec3 axisX = GetMatrixAxis( gizmoMatrix, 0 );
	const Vec3 axisY = GetMatrixAxis( gizmoMatrix, 1 );
	const Vec3 axisZ = GetMatrixAxis( gizmoMatrix, 2 );
	const Vec3 scale = transform.scale;

	Transform result = transform;
	switch( mode )
	{
	case GizmoMode::Selection:
		break;
	case GizmoMode::Translate:
		result.position = GetMatrixAxis( gizmoMatrix, 3 );
		break;
	case GizmoMode::Rotate:
		// Note: A zero scale leaves no axis to read the rotation from
		if( fabsf( scale.x ) > eps_6 && fabsf( scale.y ) > eps_6 && fabsf( scale.z ) > eps_6 )
		{
			result.rotation = QuatFromMatrix33( Matrix33( axisX * Scalar( 1.0f / scale.x ),
			                                              axisY * Scalar( 1.0f / scale.y ),
			                                              axisZ * Scalar( 1.0f / scale.z ) ) );
		}
		break;
	case GizmoMode::Scale:
		// Note: The matrix only tells the size of each axis, so a mirrored axis keeps its sign from the entity
		result.scale = Vec3( copysignf( sqrtf( axisX.LengthSq() ), scale.x ),
		                     copysignf( sqrtf( axisY.LengthSq() ), scale.y ),
		                     copysignf( sqrtf( axisZ.LengthSq() ), scale.z ) );
		break;
	}

	return result;
}

EditorGizmo::EditorGizmo( GizmoMode mode, GizmoSpace space )
    : m_Mode( mode ), m_Space( space )
{
}

void EditorGizmo::ScaleStyle( float displayScale )
{
	ImGuizmo::Style& style = ImGuizmo::GetStyle();
	style.TranslationLineThickness *= displayScale;
	style.TranslationLineArrowSize *= displayScale;
	style.RotationLineThickness *= displayScale;
	style.RotationOuterLineThickness *= displayScale;
	style.ScaleLineThickness *= displayScale;
	style.ScaleLineCircleSize *= displayScale;
	style.CenterCircleSize *= displayScale;
}

void EditorGizmo::BeginFrame()
{
	ImGuizmo::BeginFrame();
	m_bInUse = false;
	m_bOver  = false;
}

void EditorGizmo::UseCurrentWindow()
{
	ImGuizmo::SetDrawlist();
}

bool EditorGizmo::Manipulate( Vec2 position, Vec2 size, const Matrix44& view, const Matrix44& projection, Transform& transform )
{
	if( m_Mode == GizmoMode::Selection )
		return false;

	Matrix44 matrix = transform.ToMatrix44();

	ImGuizmo::SetRect( position.x, position.y, size.x, size.y );
	const bool bMoved = ImGuizmo::Manipulate( &view.m00, &projection.m00, ToGizmoOperation( m_Mode ), ToGizmoSpace( m_Space ), &matrix.m00 );
	m_bInUse          = ImGuizmo::IsUsing();
	m_bOver           = ImGuizmo::IsOver();

	if( bMoved )
	{
		transform = ApplyGizmoMatrix( m_Mode, transform, matrix );
	}
	return bMoved;
}

void EditorGizmo::DrawMenu()
{
	if( !ImGui::BeginMenu( "Gizmo" ) )
		return;

	DrawMenuItems();
	ImGui::EndMenu();
}

bool EditorGizmo::DrawDropdown()
{
	// Note: Shows what is chosen, like "Gizmo: Translate, World", and opens the same items as the menu
	const std::string preview = std::string( "Gizmo: " ) + GetModeName( m_Mode ) + ", " + GetSpaceName( m_Space );
	const bool        bOpen   = ImGui::BeginCombo( "##Gizmo", preview.c_str(), ImGuiComboFlags_WidthFitPreview );
	const bool        bOver   = ImGui::IsItemHovered();
	if( bOpen )
	{
		DrawMenuItems();
		ImGui::EndCombo();
	}
	return bOver;
}

void EditorGizmo::DrawMenuItems()
{
	for( const GizmoModeItem& item : kGizmoModeItems )
	{
		if( ImGui::MenuItem( item.label, nullptr, m_Mode == item.mode ) )
		{
			m_Mode = item.mode;
		}
	}

	ImGui::Separator();
	for( const GizmoSpaceItem& item : kGizmoSpaceItems )
	{
		if( ImGui::MenuItem( item.label, nullptr, m_Space == item.space ) )
		{
			m_Space = item.space;
		}
	}
}

const char* EditorGizmo::GetModeName( GizmoMode mode )
{
	for( const GizmoModeItem& item : kGizmoModeItems )
	{
		if( item.mode == mode )
			return item.label;
	}
	return "";
}

const char* EditorGizmo::GetSpaceName( GizmoSpace space )
{
	for( const GizmoSpaceItem& item : kGizmoSpaceItems )
	{
		if( item.space == space )
			return item.label;
	}
	return "";
}
