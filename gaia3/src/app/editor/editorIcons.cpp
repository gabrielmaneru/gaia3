#include "editorIcons.h"

#include <app/editor/editorStyle.h>
#include <core/math/mathHelpers.h>

#include <cmath>
#include <initializer_list>

using namespace EditorStyle;

namespace
{
constexpr float kGridSize = 24.0f;

// Draws in the grid of an icon, with x to the right and y down from the top left
class IconPen
{
public:
	IconPen( ImDrawList* drawList, const Vec2& center, float size )
	    : m_DrawList( drawList ), m_Unit( size / kGridSize ), m_Origin( roundf( center.x - size * 0.5f ), roundf( center.y - size * 0.5f ) )
	{
	}

	void SetColor( const ImVec4& color ) { m_Color = ImGui::GetColorU32( color ); }

	void Line( const ImVec2& from, const ImVec2& to, float width = kLineWidth ) const
	{
		m_DrawList->AddLine( ToScreen( from ), ToScreen( to ), m_Color, GetThickness( width ) );
	}

	void Outline( std::initializer_list<ImVec2> points ) const
	{
		AddPath( points );
		m_DrawList->PathStroke( m_Color, ImDrawFlags_Closed, GetThickness( kLineWidth ) );
	}

	// Note: The points go clockwise, so ImGui smooths the edges outward
	void Fill( std::initializer_list<ImVec2> points ) const
	{
		AddPath( points );
		m_DrawList->PathFillConcave( m_Color );
	}

	void Circle( const ImVec2& center, float radius ) const { m_DrawList->AddCircle( ToScreen( center ), radius * m_Unit, m_Color, 0, GetThickness( kLineWidth ) ); }
	void Disc( const ImVec2& center, float radius ) const { m_DrawList->AddCircleFilled( ToScreen( center ), radius * m_Unit, m_Color ); }
	void Ellipse( const ImVec2& center, const ImVec2& radii ) const { m_DrawList->AddEllipse( ToScreen( center ), ImVec2( radii.x * m_Unit, radii.y * m_Unit ), m_Color, 0.0f, 0, GetThickness( kLineWidth ) ); }

	// Note: Fills an arc that goes clockwise, with 0 degrees at the right, and then continues through the points of after
	void Arc( const ImVec2& center, float radius, float fromDegrees, float toDegrees, std::initializer_list<ImVec2> after ) const
	{
		m_DrawList->PathArcTo( ToScreen( center ), radius * m_Unit, ToRadians( fromDegrees ), ToRadians( toDegrees ) );
		AddPath( after );
		m_DrawList->PathStroke( m_Color, ImDrawFlags_Closed, GetThickness( kLineWidth ) );
	}

	void Curve( const ImVec2& from, const ImVec2& towards, const ImVec2& to ) const
	{
		m_DrawList->AddBezierQuadratic( ToScreen( from ), ToScreen( towards ), ToScreen( to ), m_Color, GetThickness( kLineWidth ) );
	}

private:
	static constexpr float kLineWidth = 1.8f;

	ImVec2 ToScreen( const ImVec2& point ) const { return ImVec2( m_Origin.x + point.x * m_Unit, m_Origin.y + point.y * m_Unit ); }

	// Note: Thinner lines look gray in small icons
	float GetThickness( float width ) const { return Max( width * m_Unit, 1.25f ); }

	void AddPath( std::initializer_list<ImVec2> points ) const
	{
		for( const ImVec2& point : points )
		{
			m_DrawList->PathLineTo( ToScreen( point ) );
		}
	}

	ImDrawList* m_DrawList;
	float       m_Unit;
	ImVec2      m_Origin;
	ImU32       m_Color = 0;
};

// Note: A cube seen from above a corner, with its top, left and right faces
void DrawCubeLines( const IconPen& pen )
{
	pen.Outline( { { 12.0f, 3.0f }, { 20.0f, 7.5f }, { 20.0f, 16.5f }, { 12.0f, 21.0f }, { 4.0f, 16.5f }, { 4.0f, 7.5f } } );
	pen.Line( { 12.0f, 12.0f }, { 4.0f, 7.5f } );
	pen.Line( { 12.0f, 12.0f }, { 20.0f, 7.5f } );
	pen.Line( { 12.0f, 12.0f }, { 12.0f, 21.0f } );
}

void DrawEye( const IconPen& pen )
{
	pen.Curve( { 2.5f, 12.0f }, { 12.0f, 2.0f }, { 21.5f, 12.0f } );
	pen.Curve( { 2.5f, 12.0f }, { 12.0f, 22.0f }, { 21.5f, 12.0f } );
	pen.Disc( { 12.0f, 12.0f }, 3.2f );
}
} // namespace

void EditorIcons::Draw( ImDrawList* drawList, EditorIcon icon, const Vec2& center, float size, const ImVec4& color )
{
	Draw( drawList, icon, center, size, color, color );
}

void EditorIcons::Draw( ImDrawList* drawList, EditorIcon icon, const Vec2& center, float size, const ImVec4& color, const ImVec4& accent )
{
	// Note: The whole mesh is dimmed, and the part that the selection mode picks goes over it
	const ImVec4 dimmed = WithAlpha( color, color.w * 0.5f );

	IconPen pen( drawList, center, size );
	pen.SetColor( color );
	switch( icon )
	{
	case EditorIcon::Play:
		pen.Fill( { { 7.0f, 4.0f }, { 20.0f, 12.0f }, { 7.0f, 20.0f } } );
		break;
	case EditorIcon::Pause:
		pen.Fill( { { 6.0f, 5.0f }, { 10.5f, 5.0f }, { 10.5f, 19.0f }, { 6.0f, 19.0f } } );
		pen.Fill( { { 13.5f, 5.0f }, { 18.0f, 5.0f }, { 18.0f, 19.0f }, { 13.5f, 19.0f } } );
		break;
	case EditorIcon::Stop:
		pen.Fill( { { 6.0f, 6.0f }, { 18.0f, 6.0f }, { 18.0f, 18.0f }, { 6.0f, 18.0f } } );
		break;
	case EditorIcon::Step:
		pen.Fill( { { 4.5f, 4.5f }, { 15.0f, 12.0f }, { 4.5f, 19.5f } } );
		pen.Fill( { { 16.5f, 5.0f }, { 19.5f, 5.0f }, { 19.5f, 19.0f }, { 16.5f, 19.0f } } );
		break;
	case EditorIcon::Selection:
		pen.Fill( { { 6.0f, 3.0f }, { 18.5f, 14.0f }, { 13.2f, 14.5f }, { 16.2f, 20.0f }, { 13.5f, 21.3f }, { 10.6f, 15.8f }, { 6.0f, 19.5f } } );
		break;
	case EditorIcon::Translate:
		pen.Line( { 12.0f, 5.0f }, { 12.0f, 19.0f } );
		pen.Line( { 5.0f, 12.0f }, { 19.0f, 12.0f } );
		pen.Fill( { { 12.0f, 1.5f }, { 15.5f, 6.0f }, { 8.5f, 6.0f } } );
		pen.Fill( { { 12.0f, 22.5f }, { 8.5f, 18.0f }, { 15.5f, 18.0f } } );
		pen.Fill( { { 1.5f, 12.0f }, { 6.0f, 8.5f }, { 6.0f, 15.5f } } );
		pen.Fill( { { 22.5f, 12.0f }, { 18.0f, 15.5f }, { 18.0f, 8.5f } } );
		break;
	case EditorIcon::Rotate:
		pen.Circle( { 12.0f, 12.0f }, 8.8f );
		pen.Ellipse( { 12.0f, 12.0f }, { 8.8f, 3.2f } );
		pen.Ellipse( { 12.0f, 12.0f }, { 3.2f, 8.8f } );
		break;
	case EditorIcon::Scale:
		pen.Line( { 8.0f, 16.0f }, { 17.0f, 7.0f } );
		pen.Fill( { { 14.5f, 3.0f }, { 21.0f, 3.0f }, { 21.0f, 9.5f }, { 14.5f, 9.5f } } );
		pen.Outline( { { 3.0f, 15.0f }, { 9.0f, 15.0f }, { 9.0f, 21.0f }, { 3.0f, 21.0f } } );
		break;
	case EditorIcon::Vertex:
		pen.SetColor( dimmed );
		DrawCubeLines( pen );
		pen.SetColor( accent );
		pen.Disc( { 12.0f, 12.0f }, 3.6f );
		break;
	case EditorIcon::Edge:
		pen.SetColor( dimmed );
		DrawCubeLines( pen );
		pen.SetColor( accent );
		pen.Line( { 12.0f, 12.0f }, { 12.0f, 21.0f }, 4.0f );
		break;
	case EditorIcon::Face:
		pen.SetColor( dimmed );
		DrawCubeLines( pen );
		pen.SetColor( accent );
		pen.Fill( { { 12.0f, 3.0f }, { 20.0f, 7.5f }, { 12.0f, 12.0f }, { 4.0f, 7.5f } } );
		break;
	case EditorIcon::SubMesh:
		// Note: The right half of a cube that is split in two
		pen.SetColor( dimmed );
		DrawCubeLines( pen );
		pen.SetColor( accent );
		pen.Fill( { { 12.0f, 12.0f }, { 20.0f, 7.5f }, { 20.0f, 16.5f }, { 12.0f, 21.0f } } );
		pen.Fill( { { 12.0f, 3.0f }, { 20.0f, 7.5f }, { 12.0f, 12.0f } } );
		break;
	case EditorIcon::Mesh:
		// Note: Leaves a gap between the faces to tell them apart
		pen.SetColor( accent );
		pen.Fill( { { 12.0f, 2.5f }, { 19.6f, 6.8f }, { 12.0f, 11.1f }, { 4.4f, 6.8f } } );
		pen.Fill( { { 3.7f, 8.2f }, { 11.3f, 12.5f }, { 11.3f, 21.1f }, { 3.7f, 16.8f } } );
		pen.Fill( { { 20.3f, 8.2f }, { 20.3f, 16.8f }, { 12.7f, 21.1f }, { 12.7f, 12.5f } } );
		break;
	case EditorIcon::Shown:
		DrawEye( pen );
		break;
	case EditorIcon::Hidden:
		pen.SetColor( dimmed );
		DrawEye( pen );
		pen.SetColor( color );
		pen.Line( { 4.5f, 19.5f }, { 19.5f, 4.5f } );
		break;
	case EditorIcon::Sun:
		pen.Disc( { 12.0f, 12.0f }, 4.5f );
		for( int ray = 0; ray < 8; ++ray )
		{
			const float  angle = ToRadians( 45.0f * static_cast<float>( ray ) );
			const ImVec2 direction( cosf( angle ), sinf( angle ) );
			pen.Line( { 12.0f + direction.x * 7.0f, 12.0f + direction.y * 7.0f }, { 12.0f + direction.x * 10.5f, 12.0f + direction.y * 10.5f } );
		}
		break;
	case EditorIcon::PointLight:
		pen.Arc( { 12.0f, 9.0f }, 6.5f, 130.0f, 410.0f, { { 15.0f, 16.5f }, { 9.0f, 16.5f } } );
		pen.Line( { 9.0f, 19.2f }, { 15.0f, 19.2f } );
		pen.Line( { 10.3f, 21.8f }, { 13.7f, 21.8f } );
		break;
	case EditorIcon::Camera:
		pen.Fill( { { 2.5f, 7.0f }, { 15.0f, 7.0f }, { 15.0f, 17.5f }, { 2.5f, 17.5f } } );
		pen.Fill( { { 16.5f, 11.0f }, { 22.0f, 7.5f }, { 22.0f, 17.0f }, { 16.5f, 13.5f } } );
		break;
	case EditorIcon::Add:
		pen.Line( { 12.0f, 4.0f }, { 12.0f, 20.0f }, 3.0f );
		pen.Line( { 4.0f, 12.0f }, { 20.0f, 12.0f }, 3.0f );
		break;
	case EditorIcon::Duplicate:
		// Note: A page in front of another, of which only two sides are seen
		pen.Outline( { { 9.0f, 8.0f }, { 20.0f, 8.0f }, { 20.0f, 21.0f }, { 9.0f, 21.0f } } );
		pen.Line( { 4.0f, 3.0f }, { 15.0f, 3.0f } );
		pen.Line( { 4.0f, 3.0f }, { 4.0f, 16.0f } );
		break;
	case EditorIcon::Rename:
		// Note: A pencil, with its tip down to the left
		pen.Fill( { { 15.0f, 5.0f }, { 19.0f, 9.0f }, { 8.5f, 19.5f }, { 3.5f, 20.5f }, { 4.5f, 15.5f } } );
		pen.Fill( { { 16.2f, 3.8f }, { 18.0f, 2.0f }, { 22.0f, 6.0f }, { 20.2f, 7.8f } } );
		break;
	case EditorIcon::Delete:
		// Note: A bin with its lid
		pen.Line( { 4.0f, 6.0f }, { 20.0f, 6.0f } );
		pen.Line( { 9.5f, 3.0f }, { 14.5f, 3.0f } );
		pen.Outline( { { 6.0f, 6.0f }, { 18.0f, 6.0f }, { 17.0f, 21.0f }, { 7.0f, 21.0f } } );
		pen.Line( { 10.0f, 9.5f }, { 10.0f, 17.5f } );
		pen.Line( { 14.0f, 9.5f }, { 14.0f, 17.5f } );
		break;
	case EditorIcon::Save:
		// Note: A disk, with its label and its shutter
		pen.Outline( { { 4.0f, 4.0f }, { 16.5f, 4.0f }, { 20.0f, 7.5f }, { 20.0f, 20.0f }, { 4.0f, 20.0f } } );
		pen.Fill( { { 8.0f, 4.0f }, { 15.0f, 4.0f }, { 15.0f, 9.0f }, { 8.0f, 9.0f } } );
		pen.Outline( { { 7.5f, 20.0f }, { 7.5f, 13.5f }, { 16.5f, 13.5f }, { 16.5f, 20.0f } } );
		break;
	case EditorIcon::Star:
		pen.Fill( { { 12.0f, 2.5f }, { 14.5f, 9.1f }, { 21.5f, 9.4f }, { 16.0f, 13.8f }, { 17.9f, 20.6f }, { 12.0f, 16.7f }, { 6.1f, 20.6f }, { 8.0f, 13.8f }, { 2.5f, 9.4f }, { 9.5f, 9.1f } } );
		break;
	}
}

bool EditorIcons::Button( const char* id, EditorIcon icon, const char* tooltip, bool bActive, bool bEnabled )
{
	if( bActive )
	{
		ImGui::PushStyleColor( ImGuiCol_Button, kColorAccent );
		ImGui::PushStyleColor( ImGuiCol_ButtonHovered, kColorAccentHover );
	}
	ImGui::BeginDisabled( !bEnabled );

	ImGui::PushID( id );
	const float size     = ImGui::GetFrameHeight();
	const bool  bPressed = ImGui::Button( "##Icon", ImVec2( size, size ) );
	ImGui::PopID();

	// Note: Done inside the disabled block, so ImGui also fades the icon
	const ImVec2 from = ImGui::GetItemRectMin();
	const ImVec2 to   = ImGui::GetItemRectMax();
	Draw( ImGui::GetWindowDrawList(), icon, Vec2( ( from.x + to.x ) * 0.5f, ( from.y + to.y ) * 0.5f ), size * 0.72f, kColorTextBright, bActive ? kColorTextBright : kColorAccentBright );

	ImGui::EndDisabled();
	if( bActive )
	{
		ImGui::PopStyleColor( 2 );
	}
	ImGui::SetItemTooltip( "%s", tooltip );
	return bPressed;
}
