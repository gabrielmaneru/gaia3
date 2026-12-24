#include "editorGizmo.h"

#include <app/editor/editorIcons.h>
#include <app/editor/editorStyle.h>
#include <core/math/conversions.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>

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
	EditorIcon  icon;
	const char* key;
};

constexpr GizmoModeItem kGizmoModeItems[] = {
    { "Selection", GizmoMode::Selection, EditorIcon::Selection, "Q" },
    { "Translate", GizmoMode::Translate, EditorIcon::Translate, "W" },
    { "Rotate", GizmoMode::Rotate, EditorIcon::Rotate, "E" },
    { "Scale", GizmoMode::Scale, EditorIcon::Scale, "R" },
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

// Note: Returns false when the point is behind the camera
bool ToScreen( const Matrix44& viewProjection, const Vec3& point, Vec2 position, Vec2 size, Vec2& outPixel )
{
	const Vec4 clip = viewProjection * Vec4( point, 1.0f );
	if( clip.w <= eps_6 )
		return false;

	outPixel = Vec2( position.x + ( clip.x / clip.w * 0.5f + 0.5f ) * size.x, position.y + ( 0.5f - clip.y / clip.w * 0.5f ) * size.y );
	return true;
}

float Cross2D( const Vec2& a, const Vec2& b )
{
	return a.x * b.y - a.y * b.x;
}
} // namespace

ScaledTransform ApplyGizmoMatrix( GizmoMode mode, const ScaledTransform& transform, const Matrix44& gizmoMatrix )
{
	const Vec3 axisX = GetMatrixAxis( gizmoMatrix, 0 );
	const Vec3 axisY = GetMatrixAxis( gizmoMatrix, 1 );
	const Vec3 axisZ = GetMatrixAxis( gizmoMatrix, 2 );
	const Vec3 scale = transform.scale;

	ScaledTransform result = transform;
	switch( mode )
	{
	case GizmoMode::Selection:
		break;
	case GizmoMode::Translate:
		result.position = GetMatrixAxis( gizmoMatrix, 3 );
		break;
	case GizmoMode::Rotate:
		// Note: With a scale of 0 the matrix doesn't have the rotation
		if( fabsf( scale.x ) > eps_6 && fabsf( scale.y ) > eps_6 && fabsf( scale.z ) > eps_6 )
		{
			result.rotation = GetQuatFromMatrix33( Matrix33( axisX * Scalar( 1.0f / scale.x ),
			                                                 axisY * Scalar( 1.0f / scale.y ),
			                                                 axisZ * Scalar( 1.0f / scale.z ) ) );
		}
		break;
	case GizmoMode::Scale:
		// Note: The matrix only gives the size of each axis, so the signs come from the entity's old scale
		result.scale = Vec3( copysignf( axisX.Length(), scale.x ),
		                     copysignf( axisY.Length(), scale.y ),
		                     copysignf( axisZ.Length(), scale.z ) );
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
	m_bInUse      = false;
	m_bOver       = false;
	m_bUsesWindow = false;
}

void EditorGizmo::UseCurrentWindow()
{
	ImGuizmo::SetDrawlist();
	m_bUsesWindow = true;
}

bool EditorGizmo::Manipulate( Vec2 position, Vec2 size, const Matrix44& view, const Matrix44& projection, ScaledTransform& transform )
{
	if( m_Mode == GizmoMode::Selection )
		return false;

	// Note: While a square is dragged ImGuizmo isn't called, as it would also take the click
	if( m_Mode == GizmoMode::Scale && m_ScalePlane >= 0 )
		return ManipulateScalePlanes( position, size, view, projection, transform );

	Matrix44 matrix = GetMatrix44FromScaledTransform( transform );

	ImGuizmo::SetOrthographic( IsOrthographic( projection ) );
	ImGuizmo::SetRect( position.x, position.y, size.x, size.y );
	const bool bMoved = ImGuizmo::Manipulate( &view.m00, &projection.m00, ToGizmoOperation( m_Mode ), ToGizmoSpace( m_Space ), &matrix.m00 );
	m_bInUse          = ImGuizmo::IsUsing();
	m_bOver           = ImGuizmo::IsOver();

	if( bMoved )
	{
		transform = ApplyGizmoMatrix( m_Mode, transform, matrix );
	}
	if( m_Mode == GizmoMode::Scale && !m_bInUse )
	{
		ManipulateScalePlanes( position, size, view, projection, transform );
	}
	return bMoved;
}

bool EditorGizmo::ManipulateScalePlanes( Vec2 position, Vec2 size, const Matrix44& view, const Matrix44& projection, ScaledTransform& transform )
{
	// Note: Each square is between two axes of the gizmo, a bit away from its center. It has the color of the axis that it doesn't change, like
	// the planes of ImGuizmo. A square that is seen from its side is hidden
	const Matrix44 viewProjection = projection * view;
	const Matrix44 axes           = GetMatrix44FromScaledTransform( ScaledTransform( transform.position, transform.rotation, Vec3::V_One ) );
	const Vec3     eye            = GetMatrixAxis( Inverse( view ), 3 );
	const float    reach          = Max( eye.Distance( transform.position ) * 0.05f, eps_6 );
	Vec2           center;
	Vec2           directions[3];
	bool           bSeen = ToScreen( viewProjection, transform.position, position, size, center );
	for( int axis = 0; bSeen && axis < 3; ++axis )
	{
		Vec2 end;
		bSeen            = ToScreen( viewProjection, transform.position + GetMatrixAxis( axes, axis ) * Scalar( reach ), position, size, end );
		directions[axis] = NormalizeSafe( end - center );
	}
	if( !bSeen )
	{
		m_ScalePlane = -1;
		return false;
	}

	const float inner = ImGui::GetFontSize() * 1.7f;
	const float outer = ImGui::GetFontSize() * 2.7f;
	using namespace EditorStyle;
	const ImVec4 colors[3] = { kColorAxisX, kColorAxisY, kColorAxisZ };
	const Vec2   mouse( ImGui::GetIO().MousePos.x, ImGui::GetIO().MousePos.y );
	ImDrawList*  drawList = m_bUsesWindow ? ImGui::GetWindowDrawList() : ImGui::GetBackgroundDrawList();
	int          hovered  = -1;
	for( int plane = 0; plane < 3; ++plane )
	{
		const Vec2 a = directions[( plane + 1 ) % 3];
		const Vec2 b = directions[( plane + 2 ) % 3];
		if( fabsf( Cross2D( a, b ) ) < 0.2f )
			continue;

		const Vec2 corners[4] = { center + a * Scalar( inner ) + b * Scalar( inner ), center + a * Scalar( outer ) + b * Scalar( inner ), center + a * Scalar( outer ) + b * Scalar( outer ), center + a * Scalar( inner ) + b * Scalar( outer ) };
		int        inside     = 0;
		for( int i = 0; i < 4; ++i )
		{
			inside += Cross2D( corners[( i + 1 ) % 4] - corners[i], mouse - corners[i] ) > 0.0f ? 1 : -1;
		}
		const bool bHovered = m_ScalePlane < 0 && ( inside == 4 || inside == -4 );
		hovered             = bHovered ? plane : hovered;

		const bool bActive = bHovered || m_ScalePlane == plane;
		drawList->AddQuadFilled( ImVec2( corners[0].x, corners[0].y ), ImVec2( corners[1].x, corners[1].y ), ImVec2( corners[2].x, corners[2].y ), ImVec2( corners[3].x, corners[3].y ), ImGui::GetColorU32( WithAlpha( bActive ? kColorTextBright : colors[plane], bActive ? 0.8f : 0.5f ) ) );
	}

	// Note: When the gizmo covers the whole window, it takes the clicks that aren't on an ImGui window
	const bool bWindowHovered = m_bUsesWindow ? ImGui::IsWindowHovered() : !ImGui::GetIO().WantCaptureMouse;
	if( hovered >= 0 && ImGui::IsMouseClicked( ImGuiMouseButton_Left ) && bWindowHovered )
	{
		const Vec2 diagonal = NormalizeSafe( directions[( hovered + 1 ) % 3] + directions[( hovered + 2 ) % 3] );
		m_ScalePlane        = hovered;
		m_ScaleStart        = transform.scale;
		m_ScaleFrom         = Max( Dot( mouse - center, diagonal ), 1.0f );
	}

	// Note: Both axes grow with the distance from the mouse to the center along the diagonal of the square, compared to the one at the click
	bool bMoved = false;
	if( m_ScalePlane >= 0 && !ImGui::IsMouseDown( ImGuiMouseButton_Left ) )
	{
		m_ScalePlane = -1;
	}
	else if( m_ScalePlane >= 0 )
	{
		const int   first    = ( m_ScalePlane + 1 ) % 3;
		const int   second   = ( m_ScalePlane + 2 ) % 3;
		const Vec2  diagonal = NormalizeSafe( directions[first] + directions[second] );
		const float factor   = Max( Dot( mouse - center, diagonal ) / m_ScaleFrom, 0.001f );
		Vec3        scale    = m_ScaleStart;
		scale[first] *= factor;
		scale[second] *= factor;
		bMoved          = scale != transform.scale;
		transform.scale = scale;
	}

	m_bInUse |= m_ScalePlane >= 0;
	m_bOver |= hovered >= 0;
	return bMoved;
}

void EditorGizmo::DrawMenu()
{
	if( !ImGui::BeginMenu( "Gizmo" ) )
		return;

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

	ImGui::EndMenu();
}

bool EditorGizmo::DrawButtons( bool bShowKeys )
{
	const float spacing = ImGui::GetStyle().ItemInnerSpacing.x;
	bool        bOver   = false;
	for( const GizmoModeItem& item : kGizmoModeItems )
	{
		const std::string tooltip = bShowKeys ? std::string( item.label ) + " (" + item.key + ")" : item.label;
		if( EditorIcons::Button( item.label, item.icon, tooltip.c_str(), m_Mode == item.mode ) )
		{
			m_Mode = item.mode;
		}
		bOver |= ImGui::IsItemHovered();
		ImGui::SameLine( 0.0f, spacing );
	}

	const std::string space = std::string( GetSpaceName( m_Space ) ) + "###Space";
	if( ImGui::Button( space.c_str() ) )
	{
		m_Space = m_Space == GizmoSpace::World ? GizmoSpace::Local : GizmoSpace::World;
	}
	bOver |= ImGui::IsItemHovered();
	ImGui::SetItemTooltip( "Whether the gizmo follows the world's axes or the selection's own" );
	return bOver;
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
