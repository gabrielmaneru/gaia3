#include "overlapScene.h"

#include <core/math/geometry/intersection.h>

#include <imgui.h>

#include <variant>

namespace
{
using AnyShape = std::variant<Sphere, AxisAlignedBox, OrientedBox, Capsule, Triangle, Plane, Frustum>;

AnyShape MakeShape( LabShape shape, const Matrix44& matrix )
{
	switch( shape )
	{
	case LabShape::AxisAlignedBox:
		return MakeLabAxisAlignedBox( matrix );
	case LabShape::OrientedBox:
		return MakeLabOrientedBox( matrix );
	case LabShape::Capsule:
		return MakeLabCapsule( matrix );
	case LabShape::Triangle:
		return MakeLabTriangle( matrix );
	case LabShape::Plane:
		return MakeLabPlane( matrix );
	case LabShape::Frustum:
		return MakeLabFrustum( matrix );
	default:
		return MakeLabSphere( matrix );
	}
}

// Note: Plane and frustum only as the second, they classify the first instead of overlapping it
bool CanBeFirst( LabShape shape )
{
	return shape == LabShape::Sphere || shape == LabShape::AxisAlignedBox || shape == LabShape::OrientedBox || shape == LabShape::Capsule
	       || shape == LabShape::Triangle;
}

bool CanBeSecond( LabShape shape )
{
	return CanBeFirst( shape ) || shape == LabShape::Plane || shape == LabShape::Frustum;
}
} // namespace

OverlapScene::OverlapScene()
{
	m_First  = AddHandle( "First", Vec3( -0.6f, 0.0f, 0.0f ) );
	m_Second = AddHandle( "Second", Vec3( 0.6f, 0.0f, 0.0f ) );
}

const char* OverlapScene::GetDescription() const
{
	return "Both shapes turn red when they overlap, touching included. Move or turn either with the gizmo. With a "
	       "plane or a frustum as the second shape, the first is in front, behind, inside, outside or crossing. A "
	       "frustum tests each plane alone, so a shape just outside its corner can still show as crossing.";
}

const char* OverlapScene::GetOutcomeText( Outcome outcome )
{
	switch( outcome )
	{
	case Outcome::Apart:
		return "Apart";
	case Outcome::Overlapping:
		return "Overlapping";
	case Outcome::Front:
		return "In front of the plane";
	case Outcome::Behind:
		return "Behind the plane";
	case Outcome::Crossing:
		return "Crossing";
	case Outcome::Inside:
		return "Inside the frustum";
	case Outcome::Outside:
		return "Outside the frustum";
	case Outcome::NoTest:
		break;
	}
	return "No test for this pair";
}

const Color& OverlapScene::GetOutcomeColor( Outcome outcome )
{
	switch( outcome )
	{
	case Outcome::Overlapping:
	case Outcome::Crossing:
		return Color::V_Red;
	case Outcome::Inside:
		return Color::V_Green;
	case Outcome::Behind:
		return Color::V_Purple;
	case Outcome::NoTest:
		return Color::V_Gray;
	default:
		return Color::V_LightBlue;
	}
}

void OverlapScene::Update()
{
	const Matrix44 firstMatrix  = GetHandleMatrix( m_First );
	const Matrix44 secondMatrix = GetHandleMatrix( m_Second );

	// Note: Picks the test that exists for the pair, as an overlap, a side of a plane or a side of a frustum
	m_Outcome = std::visit(
	    []( const auto& first, const auto& second ) -> Outcome {
		    if constexpr( requires { Intersects( first, second ); } )
		    {
			    return Intersects( first, second ) ? Outcome::Overlapping : Outcome::Apart;
		    }
		    else if constexpr( requires { GetPlaneSide( second, first ); } )
		    {
			    const PlaneSide side = GetPlaneSide( second, first );
			    if( side == PlaneSide::Crossing )
				    return Outcome::Crossing;

			    return side == PlaneSide::Front ? Outcome::Front : Outcome::Behind;
		    }
		    else if constexpr( requires { GetFrustumSide( second, first ); } )
		    {
			    const FrustumSide side = GetFrustumSide( second, first );
			    if( side == FrustumSide::Crossing )
				    return Outcome::Crossing;

			    return side == FrustumSide::Inside ? Outcome::Inside : Outcome::Outside;
		    }
		    else
		    {
			    return Outcome::NoTest;
		    }
	    },
	    MakeShape( m_FirstShape, firstMatrix ),
	    MakeShape( m_SecondShape, secondMatrix ) );

	const Color& color = GetOutcomeColor( m_Outcome );
	DrawLabShape( m_FirstShape, firstMatrix, color );
	DrawLabShape( m_SecondShape, secondMatrix, m_SecondShape == LabShape::Plane || m_SecondShape == LabShape::Frustum ? Color::V_White : color );
}

bool OverlapScene::GetHandleShape( u32 handle, LabShape& outShape ) const
{
	outShape = handle == m_First ? m_FirstShape : m_SecondShape;
	return true;
}

void OverlapScene::DrawShapeCombo( const char* label, LabShape& inOutShape, bool bSecond )
{
	if( !ImGui::BeginCombo( label, GetLabShapeName( inOutShape ) ) )
		return;

	for( u32 i = 0; i < static_cast<u32>( LabShape::Count ); ++i )
	{
		const LabShape shape = static_cast<LabShape>( i );
		if( !( bSecond ? CanBeSecond( shape ) : CanBeFirst( shape ) ) )
			continue;

		if( ImGui::Selectable( GetLabShapeName( shape ), shape == inOutShape ) )
		{
			inOutShape = shape;
		}
	}
	ImGui::EndCombo();
}

void OverlapScene::DrawWindow()
{
	DrawShapeCombo( "First", m_FirstShape, false );
	DrawShapeCombo( "Second", m_SecondShape, true );
	const Color& color = GetOutcomeColor( m_Outcome );
	ImGui::TextColored( ImVec4( color.r, color.g, color.b, 1.0f ), "%s", GetOutcomeText( m_Outcome ) );
}
