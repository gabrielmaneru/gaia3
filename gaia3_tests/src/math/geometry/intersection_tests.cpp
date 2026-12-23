#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/geometry/closestPoint.h>
#include <core/math/geometry/intersection.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>

#include <cfloat>
#include <math.h>

namespace
{
// Note: Spread values from -1 to 1, the same for the same i
float GetSample( int i )
{
	return sinf( static_cast<float>( i ) * 12.9898f + 78.233f );
}

OrientedBox MakeSampleBox( int i )
{
	const Vec3 center( GetSample( i ) * 2.0f, GetSample( i + 1 ) * 2.0f, GetSample( i + 2 ) * 2.0f );
	const Vec3 degrees( GetSample( i + 3 ) * 180.0f, GetSample( i + 4 ) * 180.0f, GetSample( i + 5 ) * 180.0f );
	const Vec3 halfSize( 0.3f + fabsf( GetSample( i + 6 ) ), 0.3f + fabsf( GetSample( i + 7 ) ), 0.1f + fabsf( GetSample( i + 8 ) ) );
	return OrientedBox( center, GetMatrix33FromQuat( GetQuatFromEuler( degrees ) ), halfSize );
}

void GetEdges( const OrientedBox& box, Segment outEdges[BoxTopology::kEdgeCount] )
{
	Vec3 corners[OrientedBox::kCornerCount];
	box.GetCorners( corners );
	for( u32 i = 0; i < BoxTopology::kEdgeCount; ++i )
	{
		outEdges[i] = Segment( corners[BoxTopology::kEdges[i][0]], corners[BoxTopology::kEdges[i][1]] );
	}
}

// Note: Two convex shapes that meet have an edge of one meeting the other, as every corner of their common part is
// on an edge. So the nearest an edge comes to the other shape is their distance, zero when they meet
float GetDistanceByEdges( const OrientedBox& first, const OrientedBox& second )
{
	Segment firstEdges[BoxTopology::kEdgeCount];
	Segment secondEdges[BoxTopology::kEdgeCount];
	GetEdges( first, firstEdges );
	GetEdges( second, secondEdges );

	float distanceSq = FLT_MAX;
	for( u32 i = 0; i < BoxTopology::kEdgeCount; ++i )
	{
		Vec3 onSegment;
		Vec3 onBox;
		GetClosestPoints( firstEdges[i], second, onSegment, onBox );
		distanceSq = Min( distanceSq, onSegment.DistanceSq( onBox ) );
		GetClosestPoints( secondEdges[i], first, onSegment, onBox );
		distanceSq = Min( distanceSq, onSegment.DistanceSq( onBox ) );
	}
	return sqrtf( distanceSq );
}

float GetDistanceByEdges( const Triangle& triangle, const OrientedBox& box )
{
	const Segment triangleEdges[3] = { Segment( triangle.a, triangle.b ), Segment( triangle.b, triangle.c ), Segment( triangle.c, triangle.a ) };
	Segment       boxEdges[BoxTopology::kEdgeCount];
	GetEdges( box, boxEdges );

	float distanceSq = FLT_MAX;
	Vec3  onFirst;
	Vec3  onSecond;
	for( const Segment& edge : triangleEdges )
	{
		GetClosestPoints( edge, box, onFirst, onSecond );
		distanceSq = Min( distanceSq, onFirst.DistanceSq( onSecond ) );
	}
	for( const Segment& edge : boxEdges )
	{
		GetClosestPoints( edge, triangle, onFirst, onSecond );
		distanceSq = Min( distanceSq, onFirst.DistanceSq( onSecond ) );
	}
	return sqrtf( distanceSq );
}

// Note: A right angle across, square, from 1 to 10 along -Z
Frustum MakeFrustum()
{
	return Frustum( MakePerspective( ToRadians( 90.0f ), 1.0f, 1.0f, 10.0f ) );
}
} // namespace

TEST( IntersectionTests, SpheresMeetWhenTheirCentersAreWithinBothRadii )
{
	const Sphere sphere( Vec3::V_Zero, 1.0f );
	EXPECT_TRUE( Intersects( sphere, Sphere( Vec3( 1.5f, 0.0f, 0.0f ), 1.0f ) ) );
	EXPECT_TRUE( Intersects( sphere, Sphere( Vec3( 0.0f, 3.0f, 0.0f ), 2.0f ) ) );
	EXPECT_FALSE( Intersects( sphere, Sphere( Vec3( 0.0f, 3.01f, 0.0f ), 2.0f ) ) );
	EXPECT_TRUE( Intersects( sphere, Sphere( Vec3( 0.1f, 0.0f, 0.0f ), 0.1f ) ) );
	EXPECT_TRUE( Intersects( sphere, Sphere( Vec3( 1.0f, 0.0f, 0.0f ), 0.0f ) ) );
}

TEST( IntersectionTests, AxisAlignedBoxesMeetWhenEveryAxisOverlaps )
{
	const AxisAlignedBox box( Vec3::V_Zero, Vec3::V_One );
	EXPECT_TRUE( Intersects( box, AxisAlignedBox( Vec3( 2.0f, 0.0f, 0.0f ), Vec3::V_One ) ) );
	EXPECT_FALSE( Intersects( box, AxisAlignedBox( Vec3( 2.01f, 0.0f, 0.0f ), Vec3::V_One ) ) );
	EXPECT_FALSE( Intersects( box, AxisAlignedBox( Vec3( 1.5f, 1.5f, 2.5f ), Vec3::V_One ) ) );
	EXPECT_TRUE( Intersects( box, AxisAlignedBox( Vec3( 0.5f, 0.0f, 0.0f ), Vec3( 0.1f, 0.1f, 0.1f ) ) ) );
	EXPECT_TRUE( Intersects( box, AxisAlignedBox( Vec3( 1.0f, 1.0f, 1.0f ), Vec3::V_Zero ) ) );
}

TEST( IntersectionTests, ATurnedBoxReachesFartherAlongItsDiagonal )
{
	// Note: Turned 45 degrees round Z, its edge reaches sqrt 2 along X
	const OrientedBox box( Vec3::V_Zero, Matrix33(), Vec3::V_One );
	const Matrix33    turn = GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 0.0f, 0.0f, 45.0f ) ) );
	EXPECT_TRUE( Intersects( box, OrientedBox( Vec3( 1.0f + sqrtf( 2.0f ) - 0.01f, 0.0f, 0.0f ), turn, Vec3::V_One ) ) );
	EXPECT_FALSE( Intersects( box, OrientedBox( Vec3( 1.0f + sqrtf( 2.0f ) + 0.01f, 0.0f, 0.0f ), turn, Vec3::V_One ) ) );
	EXPECT_TRUE( Intersects( box, OrientedBox( Vec3( 2.0f, 0.0f, 0.0f ), Matrix33(), Vec3::V_One ) ) );
}

TEST( IntersectionTests, OrientedBoxesAgreeWithTheDistanceBetweenThem )
{
	// Note: Each pair either meets, or is apart by more than a tolerance, as the distance from edges is the
	// reference. Many apart pairs are only separated by a cross of two edges
	int apart = 0;
	for( int i = 0; i < 400; ++i )
	{
		const OrientedBox first    = MakeSampleBox( i * 20 );
		const OrientedBox second   = MakeSampleBox( i * 20 + 10 );
		const float       distance = GetDistanceByEdges( first, second );
		if( distance > 0.0f && distance < 1e-3f )
			continue;

		EXPECT_EQ( Intersects( first, second ), distance == 0.0f ) << i;
		EXPECT_EQ( Intersects( second, first ), distance == 0.0f ) << i;
		apart += distance > 0.0f ? 1 : 0;
	}
	EXPECT_GT( apart, 40 );
}

TEST( IntersectionTests, CapsulesMeetWithinBothRadiiOfTheirSegments )
{
	const Capsule capsule( Segment( Vec3( -1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ) ), 0.5f );
	EXPECT_TRUE( Intersects( capsule, Capsule( Segment( Vec3( 0.0f, 1.0f, -1.0f ), Vec3( 0.0f, 1.0f, 1.0f ) ), 0.5f ) ) );
	EXPECT_FALSE( Intersects( capsule, Capsule( Segment( Vec3( 0.0f, 1.01f, -1.0f ), Vec3( 0.0f, 1.01f, 1.0f ) ), 0.5f ) ) );
	EXPECT_TRUE( Intersects( capsule, Capsule( Segment( Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 3.0f, 0.0f, 0.0f ) ), 0.5f ) ) );
	EXPECT_FALSE( Intersects( capsule, Capsule( Segment( Vec3( 2.1f, 0.0f, 0.0f ), Vec3( 3.0f, 0.0f, 0.0f ) ), 0.5f ) ) );
}

TEST( IntersectionTests, ASphereMeetsABoxNearItsClosestPoint )
{
	const AxisAlignedBox box( Vec3::V_Zero, Vec3::V_One );
	const OrientedBox    turned( Vec3::V_Zero, GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 0.0f, 45.0f, 0.0f ) ) ), Vec3::V_One );
	EXPECT_TRUE( Intersects( Sphere( Vec3( 2.0f, 0.0f, 0.0f ), 1.0f ), box ) );
	EXPECT_FALSE( Intersects( box, Sphere( Vec3( 2.0f, 2.0f, 0.0f ), 1.0f ) ) );
	EXPECT_TRUE( Intersects( Sphere( Vec3::V_Zero, 0.1f ), box ) );

	// Note: The turned box's edge reaches sqrt 2 along X
	EXPECT_TRUE( Intersects( Sphere( Vec3( 2.0f, 0.0f, 0.0f ), 0.6f ), turned ) );
	EXPECT_FALSE( Intersects( turned, Sphere( Vec3( 2.0f, 0.0f, 0.0f ), 0.5f ) ) );
}

TEST( IntersectionTests, ACapsuleMeetsASphereNearItsSegment )
{
	const Capsule capsule( Segment( Vec3( 0.0f, -1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) ), 0.5f );
	EXPECT_TRUE( Intersects( capsule, Sphere( Vec3( 1.0f, 0.5f, 0.0f ), 0.5f ) ) );
	EXPECT_FALSE( Intersects( Sphere( Vec3( 1.01f, 0.5f, 0.0f ), 0.5f ), capsule ) );
	EXPECT_TRUE( Intersects( capsule, Sphere( Vec3( 0.0f, 2.0f, 0.0f ), 0.5f ) ) );
	EXPECT_FALSE( Intersects( capsule, Sphere( Vec3( 0.0f, 2.1f, 0.0f ), 0.5f ) ) );
}

TEST( IntersectionTests, ACapsuleMeetsABoxNearItsSegment )
{
	const AxisAlignedBox box( Vec3::V_Zero, Vec3::V_One );
	const Capsule        overTheEdge( Segment( Vec3( -3.0f, 1.5f, 1.5f ), Vec3( 3.0f, 1.5f, 1.5f ) ), 0.71f );
	EXPECT_TRUE( Intersects( overTheEdge, box ) );
	EXPECT_FALSE( Intersects( box, Capsule( overTheEdge.segment, 0.7f ) ) );

	// Note: Through the box, with no radius
	EXPECT_TRUE( Intersects( Capsule( Segment( Vec3( -3.0f, 0.0f, 0.0f ), Vec3( 3.0f, 0.0f, 0.0f ) ), 0.0f ), box ) );

	const OrientedBox turned( Vec3::V_Zero, GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 0.0f, 0.0f, 45.0f ) ) ), Vec3::V_One );
	const Capsule     upright( Segment( Vec3( 2.0f, -1.0f, 0.0f ), Vec3( 2.0f, 1.0f, 0.0f ) ), 0.6f );
	EXPECT_TRUE( Intersects( upright, turned ) );
	EXPECT_FALSE( Intersects( turned, Capsule( upright.segment, 0.5f ) ) );
}

TEST( IntersectionTests, ATriangleMeetsASphereNearItsFace )
{
	const Triangle triangle( Vec3( -1.0f, 0.0f, -1.0f ), Vec3( 1.0f, 0.0f, -1.0f ), Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( Intersects( triangle, Sphere( Vec3( 0.0f, 0.5f, 0.0f ), 0.5f ) ) );
	EXPECT_FALSE( Intersects( Sphere( Vec3( 0.0f, 0.51f, 0.0f ), 0.5f ), triangle ) );
	EXPECT_FALSE( Intersects( triangle, Sphere( Vec3( 0.0f, 0.0f, 2.0f ), 0.5f ) ) );
}

TEST( IntersectionTests, ATriangleMeetsABoxOnEachKindOfAxis )
{
	const AxisAlignedBox box( Vec3::V_Zero, Vec3::V_One );

	// Note: Apart along a box axis, then along the triangle's normal past a corner and past an edge. The sampled test
	// below covers the edge crosses
	EXPECT_FALSE( Intersects( Triangle( Vec3( 1.5f, 0.0f, 0.0f ), Vec3( 3.0f, 1.0f, 0.0f ), Vec3( 3.0f, -1.0f, 0.0f ) ), box ) );
	EXPECT_FALSE( Intersects( box, Triangle( Vec3( 3.1f, 0.0f, 0.0f ), Vec3( 0.0f, 3.1f, 0.0f ), Vec3( 0.0f, 0.0f, 3.1f ) ) ) );
	EXPECT_TRUE( Intersects( box, Triangle( Vec3( 2.9f, 0.0f, 0.0f ), Vec3( 0.0f, 2.9f, 0.0f ), Vec3( 0.0f, 0.0f, 2.9f ) ) ) );
	EXPECT_FALSE( Intersects( Triangle( Vec3( 2.5f, 0.0f, -5.0f ), Vec3( 0.0f, 2.5f, -5.0f ), Vec3( 1.25f, 1.25f, 5.0f ) ), box ) );
	EXPECT_TRUE( Intersects( Triangle( Vec3( 1.9f, 0.0f, -5.0f ), Vec3( 0.0f, 1.9f, -5.0f ), Vec3( 0.95f, 0.95f, 5.0f ) ), box ) );

	// Note: Inside, touching a face, and with no area
	EXPECT_TRUE( Intersects( Triangle( Vec3( 0.1f, 0.0f, 0.0f ), Vec3( 0.0f, 0.1f, 0.0f ), Vec3::V_Zero ), box ) );
	EXPECT_TRUE( Intersects( Triangle( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 1.0f, 0.0f ), Vec3( 2.0f, -1.0f, 0.0f ) ), box ) );
	EXPECT_TRUE( Intersects( Triangle( Vec3( -3.0f, 0.0f, 0.0f ), Vec3( 3.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 0.0f ) ), box ) );
}

TEST( IntersectionTests, TrianglesAndOrientedBoxesAgreeWithTheDistanceBetweenThem )
{
	int apart = 0;
	for( int i = 0; i < 400; ++i )
	{
		const OrientedBox box    = MakeSampleBox( i * 30 );
		const Vec3        center = Vec3( GetSample( i * 30 + 10 ), GetSample( i * 30 + 11 ), GetSample( i * 30 + 12 ) ) * Scalar( 3.0f );
		const Triangle    triangle( center + Vec3( GetSample( i * 30 + 13 ), GetSample( i * 30 + 14 ), GetSample( i * 30 + 15 ) ),
		                            center + Vec3( GetSample( i * 30 + 16 ), GetSample( i * 30 + 17 ), GetSample( i * 30 + 18 ) ),
		                            center + Vec3( GetSample( i * 30 + 19 ), GetSample( i * 30 + 20 ), GetSample( i * 30 + 21 ) ) );
		const float       distance = GetDistanceByEdges( triangle, box );
		if( distance > 0.0f && distance < 1e-3f )
			continue;

		EXPECT_EQ( Intersects( triangle, box ), distance == 0.0f ) << i;
		apart += distance > 0.0f ? 1 : 0;
	}
	EXPECT_GT( apart, 40 );
}

TEST( IntersectionTests, AShapeIsInFrontBehindOrCrossingAPlane )
{
	const Plane plane( Vec3::V_Up, 1.0f );
	EXPECT_EQ( GetPlaneSide( plane, Sphere( Vec3( 0.0f, 3.0f, 0.0f ), 1.0f ) ), PlaneSide::Front );
	EXPECT_EQ( GetPlaneSide( plane, Sphere( Vec3( 0.0f, -1.0f, 0.0f ), 1.0f ) ), PlaneSide::Behind );
	EXPECT_EQ( GetPlaneSide( plane, Sphere( Vec3( 0.0f, 2.0f, 0.0f ), 1.0f ) ), PlaneSide::Crossing );

	EXPECT_EQ( GetPlaneSide( plane, Segment( Vec3( 0.0f, 2.0f, 0.0f ), Vec3( 5.0f, 1.5f, 0.0f ) ) ), PlaneSide::Front );
	EXPECT_EQ( GetPlaneSide( plane, Segment( Vec3( 0.0f, 2.0f, 0.0f ), Vec3( 5.0f, 0.5f, 0.0f ) ) ), PlaneSide::Crossing );
	EXPECT_EQ( GetPlaneSide( plane, Triangle( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, -1.0f, 0.0f ), Vec3( 0.0f, 0.5f, 1.0f ) ) ), PlaneSide::Behind );
	EXPECT_EQ( GetPlaneSide( plane, Capsule( Segment( Vec3( 0.0f, 3.0f, 0.0f ), Vec3( 0.0f, 5.0f, 0.0f ) ), 2.0f ) ), PlaneSide::Crossing );
	EXPECT_EQ( GetPlaneSide( plane, Capsule( Segment( Vec3( 0.0f, 3.0f, 0.0f ), Vec3( 0.0f, 5.0f, 0.0f ) ), 1.9f ) ), PlaneSide::Front );

	EXPECT_EQ( GetPlaneSide( plane, AxisAlignedBox( Vec3( 0.0f, 2.5f, 0.0f ), Vec3::V_One ) ), PlaneSide::Front );
	EXPECT_EQ( GetPlaneSide( plane, AxisAlignedBox( Vec3( 0.0f, 2.0f, 0.0f ), Vec3::V_One ) ), PlaneSide::Crossing );

	// Note: Turned 45 degrees round Z, its edge reaches sqrt 2 down
	const Matrix33 turn = GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 0.0f, 0.0f, 45.0f ) ) );
	EXPECT_EQ( GetPlaneSide( plane, OrientedBox( Vec3( 0.0f, 2.5f, 0.0f ), turn, Vec3::V_One ) ), PlaneSide::Front );
	EXPECT_EQ( GetPlaneSide( plane, OrientedBox( Vec3( 0.0f, 2.3f, 0.0f ), turn, Vec3::V_One ) ), PlaneSide::Crossing );
}

TEST( IntersectionTests, AShapeIsInsideOutsideOrCrossingAFrustum )
{
	const Frustum frustum = MakeFrustum();
	EXPECT_EQ( GetFrustumSide( frustum, Vec3( 0.0f, 0.0f, -5.0f ) ), FrustumSide::Inside );
	EXPECT_EQ( GetFrustumSide( frustum, Vec3( 0.0f, 0.0f, 5.0f ) ), FrustumSide::Outside );
	EXPECT_EQ( GetFrustumSide( frustum, Vec3( 6.0f, 0.0f, -5.0f ) ), FrustumSide::Outside );

	EXPECT_EQ( GetFrustumSide( frustum, Sphere( Vec3( 0.0f, 0.0f, -5.0f ), 1.0f ) ), FrustumSide::Inside );
	EXPECT_EQ( GetFrustumSide( frustum, Sphere( Vec3( 0.0f, 0.0f, -1.0f ), 0.5f ) ), FrustumSide::Crossing );
	EXPECT_EQ( GetFrustumSide( frustum, Sphere( Vec3( 0.0f, 0.0f, -12.0f ), 1.0f ) ), FrustumSide::Outside );

	EXPECT_EQ( GetFrustumSide( frustum, AxisAlignedBox( Vec3( 0.0f, 0.0f, -5.0f ), Vec3::V_One ) ), FrustumSide::Inside );
	EXPECT_EQ( GetFrustumSide( frustum, AxisAlignedBox( Vec3( 5.0f, 0.0f, -5.0f ), Vec3::V_One ) ), FrustumSide::Crossing );
	EXPECT_EQ( GetFrustumSide( frustum, AxisAlignedBox( Vec3( 0.0f, 0.0f, 3.0f ), Vec3::V_One ) ), FrustumSide::Outside );

	const OrientedBox turned( Vec3( 0.0f, 0.0f, -5.0f ), GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 30.0f, 20.0f, 10.0f ) ) ), Vec3::V_One );
	EXPECT_EQ( GetFrustumSide( frustum, turned ), FrustumSide::Inside );
	EXPECT_EQ( GetFrustumSide( frustum, OrientedBox( Vec3( 0.0f, 0.0f, -10.0f ), turned.axes, Vec3::V_One ) ), FrustumSide::Crossing );
}

TEST( IntersectionTests, AFrustumCanCallAShapeOutsideACornerCrossing )
{
	// Note: A unit away from the corner where the near, left and down planes meet, out between the three. It is
	// 0.92 and 0.84 past them, less than its radius, so no plane alone puts it outside
	const Frustum frustum = MakeFrustum();
	const Vec3    outward = Normalize( Vec3( -1.0f, -1.0f, 2.0f + sqrtf( 2.0f ) ) );
	const Sphere  sphere( frustum.corners[0] + outward, 0.97f );
	EXPECT_EQ( GetFrustumSide( frustum, sphere ), FrustumSide::Crossing );
	EXPECT_EQ( GetFrustumSide( frustum, GetClosestPoint( sphere, frustum.corners[0] ) ), FrustumSide::Outside );
}
