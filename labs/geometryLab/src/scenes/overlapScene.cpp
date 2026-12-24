#include "overlapScene.h"

#include <core/math/conversions.h>
#include <core/math/geometry/intersection.h>
#include <core/math/geometry/helpers.h>
#include <core/math/rigidTransform.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/collider/triangleCollider.h>
#include <core/physics/contacts/gjkEpaContacts.h>

#include <imgui.h>

#include <math.h>
#include <variant>

namespace
{
using AnyShape = std::variant<Sphere, AxisAlignedBox, OrientedBox, Capsule, Triangle, Cylinder, Plane, Frustum>;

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
	case LabShape::Cylinder:
		return MakeLabCylinder( matrix );
	case LabShape::Plane:
		return MakeLabPlane( matrix );
	case LabShape::Frustum:
		return MakeLabFrustum( matrix );
	default:
		return MakeLabSphere( matrix );
	}
}

// Note: A plane or a frustum can only be the second shape, as they tell the side that the first one is on
bool CanBeFirst( LabShape shape )
{
	return shape == LabShape::Sphere || shape == LabShape::AxisAlignedBox || shape == LabShape::OrientedBox || shape == LabShape::Capsule
	       || shape == LabShape::Triangle || shape == LabShape::Cylinder;
}

bool CanBeSecond( LabShape shape )
{
	return CanBeFirst( shape ) || shape == LabShape::Plane || shape == LabShape::Frustum;
}

// Note: The rotation that takes Y to the segment
RigidTransform GetSegmentPose( const Segment& segment )
{
	const Vec3 up = NormalizeSafe( segment.b - segment.a, Vec3::V_Up );
	Vec3       right;
	Vec3       back;
	GetPerpendicularAxes( up, right, back );
	return RigidTransform( ( segment.a + segment.b ) * Scalar( 0.5f ), GetQuatFromMatrix33( Matrix33( right, up, Cross( right, up ) ) ) );
}

// Note: The collider of each shape that can be the first, and where it is
unique<Collider> MakeCollider( const Sphere& sphere, RigidTransform& outPose )
{
	outPose = RigidTransform( sphere.center, Quat::V_Identity );
	return new_unique<SphereCollider>( sphere.radius );
}

unique<Collider> MakeCollider( const AxisAlignedBox& box, RigidTransform& outPose )
{
	outPose = RigidTransform( box.center, Quat::V_Identity );
	return new_unique<BoxCollider>( box.halfSize );
}

unique<Collider> MakeCollider( const OrientedBox& box, RigidTransform& outPose )
{
	outPose = RigidTransform( box.center, GetQuatFromMatrix33( box.axes ) );
	return new_unique<BoxCollider>( box.halfSize );
}

unique<Collider> MakeCollider( const Capsule& capsule, RigidTransform& outPose )
{
	outPose = GetSegmentPose( capsule.segment );
	return new_unique<CapsuleCollider>( capsule.radius, capsule.segment.GetLength() * 0.5f );
}

unique<Collider> MakeCollider( const Triangle& triangle, RigidTransform& outPose )
{
	outPose = RigidTransform();
	return new_unique<TriangleCollider>( triangle );
}

unique<Collider> MakeCollider( const Cylinder& cylinder, RigidTransform& outPose )
{
	outPose = GetSegmentPose( cylinder.segment );
	return new_unique<CylinderCollider>( cylinder.radius, cylinder.segment.GetLength() * 0.5f );
}

// Note: For a cylinder, which has no test of its own with the others. The physics uses GJK for it, which works for any two solids
template <typename First, typename Second>
bool IntersectsGjk( const First& first, const Second& second )
{
	RigidTransform         firstPose;
	RigidTransform         secondPose;
	const unique<Collider> firstCollider  = MakeCollider( first, firstPose );
	const unique<Collider> secondCollider = MakeCollider( second, secondPose );

	Gjk gjk( *firstCollider, firstPose, *secondCollider, secondPose );
	while( gjk.Step() )
	{
	}

	// Note: GJK only knows the middle of a round shape
	const float reach = firstCollider->GetRadius() + secondCollider->GetRadius();
	return gjk.IsOverlapping() || gjk.GetSimplex().GetNearest().Length() <= reach;
}
} // namespace

OverlapScene::OverlapScene()
{
	AddSetup( GetName(), "Both shapes turn red when they overlap." ).view.distance = 6.0f;
	SetHelp( "Touching also counts. With a plane or a frustum as the second shape, the first is in front, behind, inside, outside or "
	         "crossing. A cylinder uses GJK, like in the physics, and the others have a test for each pair. A frustum tests each plane alone, so a shape just outside its corner can still show as crossing." );

	m_First  = AddHandle( "First", Vec3( -0.6f, 0.0f, 0.0f ) );
	m_Second = AddHandle( "Second", Vec3( 0.6f, 0.0f, 0.0f ) );

	// Note: The first one crosses the second from side to side while it turns
	SetPath( m_First, []( float time ) {
		const Vec3 place( 0.6f - 2.0f * cosf( time * 0.7f ), 0.5f * sinf( time * 0.5f ), 0.0f );
		return ScaledTransform( RigidTransform( place, GetQuatFromEuler( Vec3( time * 20.0f, time * 35.0f, 0.0f ) ) ), Vec3::V_One );
	} );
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

	// Note: Uses the test that exists for the pair: whether they overlap, the side of a plane or the side of a frustum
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
		    else if constexpr( requires( RigidTransform pose ) { MakeCollider( first, pose ); MakeCollider( second, pose ); } )
		    {
			    return IntersectsGjk( first, second ) ? Outcome::Overlapping : Outcome::Apart;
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
