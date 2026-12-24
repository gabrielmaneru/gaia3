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
#include <random>

namespace
{
// Note: A value from -1 to 1, which is always the same for the same i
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

// Note: When two convex shapes touch, an edge of one touches the other, as every corner of the part they share is on an edge. So the distance
// between the shapes is the smallest one from an edge to the other shape, or zero when they touch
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

// Note: A square view of 90 degrees, from 1 to 10 along -Z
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
	// Note: Turned 45 degrees around Z, its edge reaches sqrt( 2 ) along X
	const OrientedBox box( Vec3::V_Zero, Matrix33(), Vec3::V_One );
	const Matrix33    turn = GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 0.0f, 0.0f, 45.0f ) ) );
	EXPECT_TRUE( Intersects( box, OrientedBox( Vec3( 1.0f + sqrtf( 2.0f ) - 0.01f, 0.0f, 0.0f ), turn, Vec3::V_One ) ) );
	EXPECT_FALSE( Intersects( box, OrientedBox( Vec3( 1.0f + sqrtf( 2.0f ) + 0.01f, 0.0f, 0.0f ), turn, Vec3::V_One ) ) );
	EXPECT_TRUE( Intersects( box, OrientedBox( Vec3( 2.0f, 0.0f, 0.0f ), Matrix33(), Vec3::V_One ) ) );
}

TEST( IntersectionTests, OrientedBoxesAgreeWithTheDistanceBetweenThem )
{
	// Note: Compares with the distance from the edges. Pairs that are too close to touching for that aren't tested. For many of the others, only
	// a cross product of two edges separates them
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

TEST( IntersectionTests, AnAxisAlignedBoxAndAnOrientedOneAgreeWithTwoOrientedOnes )
{
	int apart = 0;
	for( int i = 0; i < 200; ++i )
	{
		const OrientedBox    turned = MakeSampleBox( i * 20 );
		const OrientedBox    other  = MakeSampleBox( i * 20 + 10 );
		const AxisAlignedBox aligned( other.center, other.halfSize );
		const bool           bMeet = Intersects( OrientedBox( other.center, Matrix33(), other.halfSize ), turned );
		EXPECT_EQ( Intersects( aligned, turned ), bMeet ) << i;
		EXPECT_EQ( Intersects( turned, aligned ), bMeet ) << i;
		apart += bMeet ? 0 : 1;
	}
	EXPECT_GT( apart, 20 );
	EXPECT_LT( apart, 180 );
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

	// Note: The edge of the turned box reaches sqrt( 2 ) along X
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

	// Note: A capsule without radius that goes through the box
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

	// Note: Separated by an axis of the box, and then by the triangle's normal past a corner and past an edge. The test with many samples below
	// covers the cross products of the edges
	EXPECT_FALSE( Intersects( Triangle( Vec3( 1.5f, 0.0f, 0.0f ), Vec3( 3.0f, 1.0f, 0.0f ), Vec3( 3.0f, -1.0f, 0.0f ) ), box ) );
	EXPECT_FALSE( Intersects( box, Triangle( Vec3( 3.1f, 0.0f, 0.0f ), Vec3( 0.0f, 3.1f, 0.0f ), Vec3( 0.0f, 0.0f, 3.1f ) ) ) );
	EXPECT_TRUE( Intersects( box, Triangle( Vec3( 2.9f, 0.0f, 0.0f ), Vec3( 0.0f, 2.9f, 0.0f ), Vec3( 0.0f, 0.0f, 2.9f ) ) ) );
	EXPECT_FALSE( Intersects( Triangle( Vec3( 2.5f, 0.0f, -5.0f ), Vec3( 0.0f, 2.5f, -5.0f ), Vec3( 1.25f, 1.25f, 5.0f ) ), box ) );
	EXPECT_TRUE( Intersects( Triangle( Vec3( 1.9f, 0.0f, -5.0f ), Vec3( 0.0f, 1.9f, -5.0f ), Vec3( 0.95f, 0.95f, 5.0f ) ), box ) );

	// Note: A triangle inside the box, one that touches a face, and one without area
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

TEST( IntersectionTests, ATriangleMeetsACapsuleNearItsSegment )
{
	const Triangle triangle( Vec3::V_Zero, Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 2.0f ) );

	// Note: Standing over its face, going through it, and beside its longest edge
	EXPECT_TRUE( Intersects( triangle, Capsule( Segment( Vec3( 0.5f, 0.4f, 0.5f ), Vec3( 0.5f, 2.0f, 0.5f ) ), 0.5f ) ) );
	EXPECT_FALSE( Intersects( triangle, Capsule( Segment( Vec3( 0.5f, 0.6f, 0.5f ), Vec3( 0.5f, 2.0f, 0.5f ) ), 0.5f ) ) );
	EXPECT_TRUE( Intersects( Capsule( Segment( Vec3( 0.5f, -3.0f, 0.5f ), Vec3( 0.5f, 3.0f, 0.5f ) ), 0.1f ), triangle ) );
	EXPECT_TRUE( Intersects( triangle, Capsule( Segment( Vec3( 1.3f, -1.0f, 1.3f ), Vec3( 1.3f, 1.0f, 1.3f ) ), 0.45f ) ) );
	EXPECT_FALSE( Intersects( triangle, Capsule( Segment( Vec3( 1.3f, -1.0f, 1.3f ), Vec3( 1.3f, 1.0f, 1.3f ) ), 0.4f ) ) );
}

TEST( IntersectionTests, TrianglesAgreeWithTheDistanceBetweenThem )
{
	std::mt19937                          random( 1 );
	std::uniform_real_distribution<float> spread( -1.0f, 1.0f );

	int apart    = 0;
	int touching = 0;
	for( int i = 0; i < 600; ++i )
	{
		Triangle triangles[2];
		for( int j = 0; j < 2; ++j )
		{
			for( int corner = 0; corner < 3; ++corner )
			{
				const Vec3 place( spread( random ), spread( random ), spread( random ) );
				( corner == 0 ? triangles[j].a : corner == 1 ? triangles[j].b
				                                             : triangles[j].c ) = place + Vec3( static_cast<float>( j ) * 0.5f, 0.0f, 0.0f );
			}
		}

		// Note: When two triangles touch, an edge of one touches the other
		float distance = FLT_MAX;
		for( int j = 0; j < 2; ++j )
		{
			const Triangle& edges = triangles[j];
			for( const Segment& edge : { Segment( edges.a, edges.b ), Segment( edges.b, edges.c ), Segment( edges.c, edges.a ) } )
			{
				Vec3 onEdge;
				Vec3 onOther;
				GetClosestPoints( edge, triangles[1 - j], onEdge, onOther );
				distance = Min( distance, onEdge.Distance( onOther ) );
			}
		}
		if( distance > 1e-6f && distance < 1e-3f )
			continue;

		const bool bTouching = distance <= 1e-6f;
		EXPECT_EQ( Intersects( triangles[0], triangles[1] ), bTouching ) << i;
		EXPECT_EQ( Intersects( triangles[1], triangles[0] ), bTouching ) << i;
		apart += bTouching ? 0 : 1;
		touching += bTouching ? 1 : 0;
	}
	EXPECT_GT( apart, 60 );
	EXPECT_GT( touching, 60 );
}

TEST( IntersectionTests, TrianglesOnTheSamePlaneMeetInsideTheirSides )
{
	const Triangle triangle( Vec3::V_Zero, Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ) );
	const Triangle opposite( Vec3( 1.0f, 0.0f, 1.0f ), Vec3( 1.0f, 0.0f, 0.2f ), Vec3( 0.2f, 0.0f, 1.0f ) );
	EXPECT_FALSE( Intersects( triangle, opposite ) );
	EXPECT_TRUE( Intersects( triangle, opposite.Transformed( MakeTranslation( Vec3( -0.2f, 0.0f, -0.2f ) ) ) ) );
	EXPECT_TRUE( Intersects( triangle, triangle ) );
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

	// Note: A standing cylinder ends at its cap, a lying one at its side, and one that leans at the edge of its cap
	EXPECT_EQ( GetPlaneSide( plane, Cylinder( Segment( Vec3( 0.0f, 1.1f, 0.0f ), Vec3( 0.0f, 3.0f, 0.0f ) ), 1.0f ) ), PlaneSide::Front );
	EXPECT_EQ( GetPlaneSide( plane, Cylinder( Segment( Vec3( -1.0f, 1.9f, 0.0f ), Vec3( 1.0f, 1.9f, 0.0f ) ), 1.0f ) ), PlaneSide::Crossing );
	EXPECT_EQ( GetPlaneSide( plane, Cylinder( Segment( Vec3( 0.0f, 1.8f, 0.0f ), Vec3( 1.0f, 2.8f, 0.0f ) ), 1.0f ) ), PlaneSide::Front );
	EXPECT_EQ( GetPlaneSide( plane, Cylinder( Segment( Vec3( 0.0f, 1.6f, 0.0f ), Vec3( 1.0f, 2.6f, 0.0f ) ), 1.0f ) ), PlaneSide::Crossing );

	// Note: Turned 45 degrees around Z, its edge reaches sqrt( 2 ) down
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

	const Segment along( Vec3( 0.0f, 0.0f, -9.0f ), Vec3( 0.0f, 0.0f, -3.0f ) );
	const Segment across( Vec3( 0.0f, 0.0f, -5.0f ), Vec3( 8.0f, 0.0f, -5.0f ) );
	const Segment behind( Vec3( -1.0f, 0.0f, 2.0f ), Vec3( 1.0f, 0.0f, 2.0f ) );
	EXPECT_EQ( GetFrustumSide( frustum, Capsule( along, 0.5f ) ), FrustumSide::Inside );
	EXPECT_EQ( GetFrustumSide( frustum, Capsule( across, 0.5f ) ), FrustumSide::Crossing );
	EXPECT_EQ( GetFrustumSide( frustum, Capsule( behind, 0.5f ) ), FrustumSide::Outside );

	// Note: The capsule's round end goes over the far plane, and the cylinder's cap ends before it
	EXPECT_EQ( GetFrustumSide( frustum, Capsule( along, 1.5f ) ), FrustumSide::Crossing );
	EXPECT_EQ( GetFrustumSide( frustum, Cylinder( along, 1.5f ) ), FrustumSide::Inside );
	EXPECT_EQ( GetFrustumSide( frustum, Cylinder( across, 0.5f ) ), FrustumSide::Crossing );
	EXPECT_EQ( GetFrustumSide( frustum, Cylinder( behind, 0.5f ) ), FrustumSide::Outside );

	EXPECT_EQ( GetFrustumSide( frustum, Triangle( Vec3( -1.0f, 0.0f, -5.0f ), Vec3( 1.0f, 0.0f, -5.0f ), Vec3( 0.0f, 1.0f, -4.0f ) ) ), FrustumSide::Inside );
	EXPECT_EQ( GetFrustumSide( frustum, Triangle( Vec3( -1.0f, 0.0f, -5.0f ), Vec3( 9.0f, 0.0f, -5.0f ), Vec3( 0.0f, 1.0f, -4.0f ) ) ), FrustumSide::Crossing );
	EXPECT_EQ( GetFrustumSide( frustum, Triangle( Vec3( 6.0f, 0.0f, -5.0f ), Vec3( 9.0f, 0.0f, -5.0f ), Vec3( 7.0f, 1.0f, -4.0f ) ) ), FrustumSide::Outside );

	const OrientedBox turned( Vec3( 0.0f, 0.0f, -5.0f ), GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 30.0f, 20.0f, 10.0f ) ) ), Vec3::V_One );
	EXPECT_EQ( GetFrustumSide( frustum, turned ), FrustumSide::Inside );
	EXPECT_EQ( GetFrustumSide( frustum, OrientedBox( Vec3( 0.0f, 0.0f, -10.0f ), turned.axes, Vec3::V_One ) ), FrustumSide::Crossing );
}

TEST( IntersectionTests, AFrustumCanCallAShapeOutsideACornerCrossing )
{
	// Note: The center is one unit away from the corner where the near, left and down planes meet. It is only 0.92 and 0.84 past the planes, less
	// than the radius, so no plane alone has the sphere outside
	const Frustum frustum = MakeFrustum();
	const Vec3    outward = Normalize( Vec3( -1.0f, -1.0f, 2.0f + sqrtf( 2.0f ) ) );
	const Sphere  sphere( frustum.corners[0] + outward, 0.97f );
	EXPECT_EQ( GetFrustumSide( frustum, sphere ), FrustumSide::Crossing );
	EXPECT_EQ( GetFrustumSide( frustum, GetClosestPoint( sphere, frustum.corners[0] ) ), FrustumSide::Outside );
}
