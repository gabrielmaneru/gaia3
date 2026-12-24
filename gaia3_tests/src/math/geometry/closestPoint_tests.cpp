#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/geometry/closestPoint.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>

#include <cfloat>
#include <math.h>

namespace
{
// Note: Points in a cube of 6 units around the origin, some near the shapes and some far
Vec3 GetSamplePoint( int i )
{
	const float step = static_cast<float>( i );
	return Vec3( 3.0f * sinf( step * 1.7f ), 3.0f * cosf( step * 0.9f ), 3.0f * sinf( step * 2.3f + 1.0f ) );
}

// Note: The smallest squared distance to many points spread over the whole triangle
float GetSampledDistanceSq( const Triangle& triangle, const Vec3& point )
{
	constexpr int kSteps = 60;
	float         best   = point.DistanceSq( triangle.a );
	for( int i = 0; i <= kSteps; ++i )
	{
		for( int j = 0; i + j <= kSteps; ++j )
		{
			const float u      = static_cast<float>( i ) / kSteps;
			const float v      = static_cast<float>( j ) / kSteps;
			const Vec3  sample = triangle.a + ( triangle.b - triangle.a ) * Scalar( u ) + ( triangle.c - triangle.a ) * Scalar( v );
			best               = Min( best, point.DistanceSq( sample ) );
		}
	}
	return best;
}
} // namespace

TEST( ClosestPointTests, ASegmentClampsToItsEnds )
{
	const Segment segment( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 4.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( GetClosestPoint( segment, Vec3( 1.0f, 3.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( GetClosestPoint( segment, Vec3( -2.0f, 1.0f, 1.0f ) ) == segment.a );
	EXPECT_TRUE( GetClosestPoint( segment, Vec3( 9.0f, -1.0f, 0.0f ) ) == segment.b );
	EXPECT_TRUE( IsClose( GetClosestPoint( segment, Vec3( 2.0f, 0.0f, 0.0f ) ), Vec3( 2.0f, 0.0f, 0.0f ), 1e-6f ) );

	// Note: With both ends at the same place, the segment is a point
	const Segment point( Vec3::V_One, Vec3::V_One );
	EXPECT_TRUE( GetClosestPoint( point, Vec3( 5.0f, 0.0f, 0.0f ) ) == Vec3::V_One );
}

TEST( ClosestPointTests, APlaneTakesThePointStraightOntoIt )
{
	const Plane plane = Plane::FromPointAndNormal( Vec3( 0.0f, 2.0f, 0.0f ), Vec3( 0.0f, 1.0f, 1.0f ) );
	for( int i = 0; i < 20; ++i )
	{
		const Vec3 point   = GetSamplePoint( i );
		const Vec3 closest = GetClosestPoint( plane, point );
		EXPECT_NEAR( plane.GetSignedDistance( closest ), 0.0f, 1e-5f ) << i;
		EXPECT_NEAR( point.Distance( closest ), fabsf( plane.GetSignedDistance( point ) ), 1e-5f ) << i;
	}
}

TEST( ClosestPointTests, ASphereKeepsPointsInsideAndPullsOthersToItsSurface )
{
	const Sphere sphere( Vec3( 1.0f, 0.0f, 0.0f ), 2.0f );
	EXPECT_TRUE( IsClose( GetClosestPoint( sphere, Vec3( 6.0f, 0.0f, 0.0f ) ), Vec3( 3.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( GetClosestPoint( sphere, Vec3( 2.0f, 1.0f, 0.0f ) ) == Vec3( 2.0f, 1.0f, 0.0f ) );
	EXPECT_TRUE( GetClosestPoint( sphere, sphere.center ) == sphere.center );
	EXPECT_TRUE( GetClosestPoint( sphere, Vec3( 3.0f, 0.0f, 0.0f ) ) == Vec3( 3.0f, 0.0f, 0.0f ) );
}

TEST( ClosestPointTests, AnAxisAlignedBoxClampsEachAxis )
{
	const AxisAlignedBox box( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 2.0f, 3.0f ) );
	EXPECT_TRUE( GetClosestPoint( box, Vec3( 5.0f, 0.5f, -1.0f ) ) == Vec3( 1.0f, 0.5f, -1.0f ) );
	EXPECT_TRUE( GetClosestPoint( box, Vec3( 5.0f, -5.0f, 5.0f ) ) == Vec3( 1.0f, -2.0f, 3.0f ) );
	EXPECT_TRUE( GetClosestPoint( box, Vec3( 0.5f, 0.5f, 0.5f ) ) == Vec3( 0.5f, 0.5f, 0.5f ) );

	// Note: A box without size is a point
	EXPECT_TRUE( GetClosestPoint( AxisAlignedBox( Vec3::V_One, Vec3::V_Zero ), Vec3( 4.0f, 4.0f, 4.0f ) ) == Vec3::V_One );
}

TEST( ClosestPointTests, AnOrientedBoxClampsAlongItsOwnAxes )
{
	// Note: Gives the same as an axis aligned box when both are moved to the space of the box
	const Matrix33       turn = GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 30.0f, 45.0f, 10.0f ) ) );
	const OrientedBox    box( Vec3( 1.0f, 2.0f, 3.0f ), turn, Vec3( 1.0f, 0.5f, 2.0f ) );
	const AxisAlignedBox local( Vec3::V_Zero, box.halfSize );
	for( int i = 0; i < 20; ++i )
	{
		const Vec3 point    = box.center + GetSamplePoint( i );
		const Vec3 expected = box.center + turn * GetClosestPoint( local, Transpose( turn ) * ( point - box.center ) );
		EXPECT_TRUE( IsClose( GetClosestPoint( box, point ), expected, 1e-5f ) ) << i;
	}
	EXPECT_TRUE( IsClose( GetClosestPoint( box, box.center ), box.center, 1e-6f ) );
}

TEST( ClosestPointTests, ACapsuleIsItsSegmentGrownByItsRadius )
{
	const Capsule capsule( Segment( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 0.0f, 4.0f, 0.0f ) ), 1.0f );
	EXPECT_TRUE( IsClose( GetClosestPoint( capsule, Vec3( 3.0f, 2.0f, 0.0f ) ), Vec3( 1.0f, 2.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetClosestPoint( capsule, Vec3( 0.0f, 7.0f, 0.0f ) ), Vec3( 0.0f, 5.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( GetClosestPoint( capsule, Vec3( 0.5f, 1.0f, 0.0f ) ) == Vec3( 0.5f, 1.0f, 0.0f ) );
}

TEST( ClosestPointTests, ATriangleGivesItsNearestCornerEdgeOrFace )
{
	const Triangle triangle( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 4.0f, 0.0f, 0.0f ), Vec3( 0.0f, 4.0f, 0.0f ) );

	// Note: Tests the face, then each corner and then each edge
	EXPECT_TRUE( IsClose( GetClosestPoint( triangle, Vec3( 1.0f, 1.0f, 5.0f ) ), Vec3( 1.0f, 1.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( GetClosestPoint( triangle, Vec3( -1.0f, -1.0f, 2.0f ) ) == triangle.a );
	EXPECT_TRUE( GetClosestPoint( triangle, Vec3( 6.0f, -1.0f, 0.0f ) ) == triangle.b );
	EXPECT_TRUE( GetClosestPoint( triangle, Vec3( -1.0f, 6.0f, 0.0f ) ) == triangle.c );
	EXPECT_TRUE( IsClose( GetClosestPoint( triangle, Vec3( 2.0f, -3.0f, 1.0f ) ), Vec3( 2.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetClosestPoint( triangle, Vec3( -3.0f, 2.0f, 0.0f ) ), Vec3( 0.0f, 2.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetClosestPoint( triangle, Vec3( 3.0f, 3.0f, 0.0f ) ), Vec3( 2.0f, 2.0f, 0.0f ), 1e-6f ) );
}

TEST( ClosestPointTests, NoSampleOfATriangleIsNearerThanItsClosestPoint )
{
	const Triangle triangle( Vec3( -1.0f, 0.5f, 0.0f ), Vec3( 2.0f, -1.0f, 1.0f ), Vec3( 0.5f, 2.0f, -1.5f ) );
	for( int i = 0; i < 40; ++i )
	{
		const Vec3  point   = GetSamplePoint( i );
		const float closest = point.DistanceSq( GetClosestPoint( triangle, point ) );
		EXPECT_LE( closest, GetSampledDistanceSq( triangle, point ) + 1e-5f ) << i;

		// Note: Some sample is almost as near, so the closest point is really on the triangle
		EXPECT_NEAR( sqrtf( closest ), sqrtf( GetSampledDistanceSq( triangle, point ) ), 0.06f ) << i;
	}
}

TEST( ClosestPointTests, ATriangleWithNoAreaIsItsEdges )
{
	const Triangle inLine( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 4.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( GetClosestPoint( inLine, Vec3( 3.0f, 2.0f, 0.0f ) ), Vec3( 3.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetClosestPoint( inLine, Vec3( 1.0f, 0.0f, -2.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );

	const Triangle point( Vec3::V_One, Vec3::V_One, Vec3::V_One );
	EXPECT_TRUE( GetClosestPoint( point, Vec3::V_Zero ) == Vec3::V_One );
}

TEST( ClosestPointTests, TwoSegmentsMeetAtRightAnglesToBoth )
{
	// Note: The lines aren't parallel and don't cross, as one is above the other
	const Segment first( Vec3( -2.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ) );
	const Segment second( Vec3( 1.0f, 3.0f, -2.0f ), Vec3( 1.0f, 3.0f, 2.0f ) );
	Vec3          onFirst;
	Vec3          onSecond;
	GetClosestPoints( first, second, onFirst, onSecond );
	EXPECT_TRUE( IsClose( onFirst, Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( onSecond, Vec3( 1.0f, 3.0f, 0.0f ), 1e-6f ) );

	// Note: For segments that cross, both points are where they do
	GetClosestPoints( first, Segment( Vec3( 0.0f, -1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) ), onFirst, onSecond );
	EXPECT_TRUE( IsClose( onFirst, Vec3::V_Zero, 1e-6f ) );
	EXPECT_TRUE( IsClose( onSecond, Vec3::V_Zero, 1e-6f ) );

	// Note: One segment is past the end of the other, so that end is the closest point
	GetClosestPoints( first, Segment( Vec3( 5.0f, 1.0f, -1.0f ), Vec3( 5.0f, 1.0f, 1.0f ) ), onFirst, onSecond );
	EXPECT_TRUE( IsClose( onFirst, first.b, 1e-6f ) );
	EXPECT_TRUE( IsClose( onSecond, Vec3( 5.0f, 1.0f, 0.0f ), 1e-6f ) );
}

TEST( ClosestPointTests, ParallelSegmentsGiveAPairAtTheirGap )
{
	const Segment first( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 4.0f, 0.0f, 0.0f ) );
	Vec3          onFirst;
	Vec3          onSecond;

	// Note: The segments are parallel, and any pair of points where they overlap is right
	GetClosestPoints( first, Segment( Vec3( 2.0f, 1.0f, 0.0f ), Vec3( 6.0f, 1.0f, 0.0f ) ), onFirst, onSecond );
	EXPECT_NEAR( onFirst.Distance( onSecond ), 1.0f, 1e-6f );
	EXPECT_GE( onFirst.x, 2.0f - 1e-6f );

	// Note: The segments are on the same line, so the closest points are the ends that face each other
	GetClosestPoints( first, Segment( Vec3( 7.0f, 0.0f, 0.0f ), Vec3( 9.0f, 0.0f, 0.0f ) ), onFirst, onSecond );
	EXPECT_TRUE( IsClose( onFirst, first.b, 1e-6f ) );
	EXPECT_TRUE( IsClose( onSecond, Vec3( 7.0f, 0.0f, 0.0f ), 1e-6f ) );
}

TEST( ClosestPointTests, SegmentsWithTheirEndsTogetherArePoints )
{
	const Segment point( Vec3( 1.0f, 5.0f, 0.0f ), Vec3( 1.0f, 5.0f, 0.0f ) );
	const Segment line( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 4.0f, 0.0f, 0.0f ) );
	Vec3          onFirst;
	Vec3          onSecond;
	GetClosestPoints( point, line, onFirst, onSecond );
	EXPECT_TRUE( onFirst == point.a );
	EXPECT_TRUE( IsClose( onSecond, Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );

	GetClosestPoints( line, point, onFirst, onSecond );
	EXPECT_TRUE( IsClose( onFirst, Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( onSecond == point.a );

	GetClosestPoints( point, Segment( Vec3::V_Zero, Vec3::V_Zero ), onFirst, onSecond );
	EXPECT_TRUE( onFirst == point.a );
	EXPECT_TRUE( onSecond == Vec3::V_Zero );
}

TEST( ClosestPointTests, NoSamplesOfTwoSegmentsAreNearerThanTheirClosestPair )
{
	for( int i = 0; i < 30; ++i )
	{
		const Segment first( GetSamplePoint( i ), GetSamplePoint( i + 100 ) );
		const Segment second( GetSamplePoint( i + 200 ), GetSamplePoint( i + 300 ) );
		Vec3          onFirst;
		Vec3          onSecond;
		GetClosestPoints( first, second, onFirst, onSecond );
		const float distance = onFirst.Distance( onSecond );

		EXPECT_NEAR( onFirst.Distance( GetClosestPoint( first, onFirst ) ), 0.0f, 1e-5f ) << i;
		EXPECT_NEAR( onSecond.Distance( GetClosestPoint( second, onSecond ) ), 0.0f, 1e-5f ) << i;
		for( int step = 0; step <= 50; ++step )
		{
			const Vec3 sample = first.GetPoint( static_cast<float>( step ) / 50.0f );
			EXPECT_GE( sample.Distance( GetClosestPoint( second, sample ) ), distance - 1e-5f ) << i;
		}
	}
}

TEST( ClosestPointTests, ASegmentThroughATriangleMeetsItWhereItCrosses )
{
	const Triangle triangle( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 4.0f, 0.0f, 0.0f ), Vec3( 0.0f, 4.0f, 0.0f ) );
	Vec3           onSegment;
	Vec3           onTriangle;
	GetClosestPoints( Segment( Vec3( 1.0f, 1.0f, -2.0f ), Vec3( 1.0f, 1.0f, 2.0f ) ), triangle, onSegment, onTriangle );
	EXPECT_TRUE( IsClose( onSegment, Vec3( 1.0f, 1.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( onTriangle, Vec3( 1.0f, 1.0f, 0.0f ), 1e-6f ) );

	// Note: This segment crosses the plane of the triangle, but outside the triangle
	GetClosestPoints( Segment( Vec3( 6.0f, 1.0f, -2.0f ), Vec3( 6.0f, 1.0f, 2.0f ) ), triangle, onSegment, onTriangle );
	EXPECT_TRUE( IsClose( onSegment, Vec3( 6.0f, 1.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( onTriangle, triangle.b, 1e-6f ) );
}

TEST( ClosestPointTests, ASegmentBesideATriangleIsNearestAtAnEndOrAnEdge )
{
	const Triangle triangle( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 4.0f, 0.0f, 0.0f ), Vec3( 0.0f, 4.0f, 0.0f ) );
	Vec3           onSegment;
	Vec3           onTriangle;

	// Note: The segment is above the face and at a right angle to it, so its lower end is the nearest
	GetClosestPoints( Segment( Vec3( 1.0f, 1.0f, 2.0f ), Vec3( 1.0f, 1.0f, 5.0f ) ), triangle, onSegment, onTriangle );
	EXPECT_TRUE( IsClose( onSegment, Vec3( 1.0f, 1.0f, 2.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( onTriangle, Vec3( 1.0f, 1.0f, 0.0f ), 1e-6f ) );

	// Note: The segment passes next to an edge, so the nearest point is on that edge
	GetClosestPoints( Segment( Vec3( 2.0f, -1.0f, -3.0f ), Vec3( 2.0f, -1.0f, 3.0f ) ), triangle, onSegment, onTriangle );
	EXPECT_TRUE( IsClose( onSegment, Vec3( 2.0f, -1.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( onTriangle, Vec3( 2.0f, 0.0f, 0.0f ), 1e-6f ) );

	// Note: The segment is inside the triangle, so they touch
	GetClosestPoints( Segment( Vec3( 0.5f, 0.5f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ) ), triangle, onSegment, onTriangle );
	EXPECT_NEAR( onSegment.Distance( onTriangle ), 0.0f, 1e-6f );
}

TEST( ClosestPointTests, NoSampleOfASegmentIsNearerToATriangleThanTheirClosestPair )
{
	const Triangle triangle( Vec3( -1.0f, 0.5f, 0.0f ), Vec3( 2.0f, -1.0f, 1.0f ), Vec3( 0.5f, 2.0f, -1.5f ) );
	for( int i = 0; i < 30; ++i )
	{
		const Segment segment( GetSamplePoint( i ), GetSamplePoint( i + 100 ) );
		Vec3          onSegment;
		Vec3          onTriangle;
		GetClosestPoints( segment, triangle, onSegment, onTriangle );
		const float distance = onSegment.Distance( onTriangle );

		EXPECT_NEAR( onSegment.Distance( GetClosestPoint( segment, onSegment ) ), 0.0f, 1e-5f ) << i;
		EXPECT_NEAR( onTriangle.Distance( GetClosestPoint( triangle, onTriangle ) ), 0.0f, 1e-5f ) << i;
		for( int step = 0; step <= 50; ++step )
		{
			const Vec3 sample = segment.GetPoint( static_cast<float>( step ) / 50.0f );
			EXPECT_GE( sample.Distance( GetClosestPoint( triangle, sample ) ), distance - 1e-5f ) << i;
		}
	}
}

TEST( ClosestPointTests, ASegmentAndABoxMatchSamplingAlongTheSegment )
{
	const OrientedBox box( Vec3( 0.5f, -0.2f, 0.1f ), GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 25.0f, -40.0f, 60.0f ) ) ), Vec3( 1.0f, 0.5f, 0.8f ) );
	for( int i = 0; i < 40; ++i )
	{
		const Segment segment( GetSamplePoint( i ), GetSamplePoint( i + 100 ) );
		Vec3          onSegment;
		Vec3          onBox;
		GetClosestPoints( segment, box, onSegment, onBox );

		float sampled = FLT_MAX;
		for( int step = 0; step <= 2000; ++step )
		{
			const Vec3 point = segment.GetPoint( static_cast<float>( step ) / 2000.0f );
			sampled          = Min( sampled, point.DistanceSq( GetClosestPoint( box, point ) ) );
		}
		EXPECT_TRUE( IsClose( GetClosestPoint( box, onSegment ), onBox, 1e-5f ) ) << i;
		EXPECT_LE( onSegment.DistanceSq( onBox ), sampled + 1e-5f ) << i;
		EXPECT_NEAR( sqrtf( onSegment.DistanceSq( onBox ) ), sqrtf( sampled ), 1e-2f ) << i;
	}
}

TEST( ClosestPointTests, ASegmentThroughABoxGivesItsFirstPointInside )
{
	const AxisAlignedBox box( Vec3::V_Zero, Vec3::V_One );
	Vec3                 onSegment;
	Vec3                 onBox;
	GetClosestPoints( Segment( Vec3( -3.0f, 0.5f, 0.0f ), Vec3( 3.0f, 0.5f, 0.0f ) ), box, onSegment, onBox );
	EXPECT_TRUE( IsClose( onSegment, Vec3( -1.0f, 0.5f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( onBox, onSegment, 1e-6f ) );

	// Note: The segment starts inside the box, so the start is the answer
	GetClosestPoints( Segment( Vec3( 0.2f, 0.0f, 0.0f ), Vec3( 3.0f, 0.0f, 0.0f ) ), box, onSegment, onBox );
	EXPECT_TRUE( IsClose( onSegment, Vec3( 0.2f, 0.0f, 0.0f ), 1e-6f ) );
}

TEST( ClosestPointTests, ASegmentBesideABoxFindsTheNearestEdge )
{
	// Note: Passes over the top front edge of the box, a bit above it and in front of it
	const AxisAlignedBox box( Vec3::V_Zero, Vec3::V_One );
	Vec3                 onSegment;
	Vec3                 onBox;
	GetClosestPoints( Segment( Vec3( -3.0f, 2.0f, 2.0f ), Vec3( 3.0f, 2.0f, 2.0f ) ), box, onSegment, onBox );
	EXPECT_NEAR( onSegment.Distance( onBox ), sqrtf( 2.0f ), 1e-5f );
	EXPECT_NEAR( onBox.y, 1.0f, 1e-6f );
	EXPECT_NEAR( onBox.z, 1.0f, 1e-6f );

	// Note: A segment without length, and one that is parallel to a face
	GetClosestPoints( Segment( Vec3( 3.0f, 0.0f, 0.0f ), Vec3( 3.0f, 0.0f, 0.0f ) ), box, onSegment, onBox );
	EXPECT_TRUE( IsClose( onBox, Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );
	GetClosestPoints( Segment( Vec3( -0.5f, 3.0f, 0.0f ), Vec3( 0.5f, 3.0f, 0.0f ) ), box, onSegment, onBox );
	EXPECT_NEAR( onSegment.Distance( onBox ), 2.0f, 1e-6f );
}
