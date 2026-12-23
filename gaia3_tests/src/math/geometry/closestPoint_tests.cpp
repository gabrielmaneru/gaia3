#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/geometry/closestPoint.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>

#include <cfloat>
#include <math.h>

namespace
{
// Note: Points spread round a 6 wide cube about the origin, near and far from the shapes
Vec3 GetSamplePoint( int i )
{
	const float step = static_cast<float>( i );
	return Vec3( 3.0f * sinf( step * 1.7f ), 3.0f * cosf( step * 0.9f ), 3.0f * sinf( step * 2.3f + 1.0f ) );
}

// Note: The point of a triangle at weights u and v of b and c, sampled over its whole face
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

	// Note: With its ends together it is a point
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

	// Note: A box of no size is a point
	EXPECT_TRUE( GetClosestPoint( AxisAlignedBox( Vec3::V_One, Vec3::V_Zero ), Vec3( 4.0f, 4.0f, 4.0f ) ) == Vec3::V_One );
}

TEST( ClosestPointTests, AnOrientedBoxClampsAlongItsOwnAxes )
{
	// Note: The same as the axis aligned box once both are turned into the box's space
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

	// Note: The face, then each corner, then each edge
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

		// Note: And the sampling finds a point nearly as near, so the closest point is on the triangle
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
	// Note: Skew lines, one above the other
	const Segment first( Vec3( -2.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ) );
	const Segment second( Vec3( 1.0f, 3.0f, -2.0f ), Vec3( 1.0f, 3.0f, 2.0f ) );
	Vec3          onFirst;
	Vec3          onSecond;
	GetClosestPoints( first, second, onFirst, onSecond );
	EXPECT_TRUE( IsClose( onFirst, Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( onSecond, Vec3( 1.0f, 3.0f, 0.0f ), 1e-6f ) );

	// Note: Crossing segments meet at the crossing
	GetClosestPoints( first, Segment( Vec3( 0.0f, -1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) ), onFirst, onSecond );
	EXPECT_TRUE( IsClose( onFirst, Vec3::V_Zero, 1e-6f ) );
	EXPECT_TRUE( IsClose( onSecond, Vec3::V_Zero, 1e-6f ) );

	// Note: Beyond the end of one, its end is the closest
	GetClosestPoints( first, Segment( Vec3( 5.0f, 1.0f, -1.0f ), Vec3( 5.0f, 1.0f, 1.0f ) ), onFirst, onSecond );
	EXPECT_TRUE( IsClose( onFirst, first.b, 1e-6f ) );
	EXPECT_TRUE( IsClose( onSecond, Vec3( 5.0f, 1.0f, 0.0f ), 1e-6f ) );
}

TEST( ClosestPointTests, ParallelSegmentsGiveAPairAtTheirGap )
{
	const Segment first( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 4.0f, 0.0f, 0.0f ) );
	Vec3          onFirst;
	Vec3          onSecond;

	// Note: Side by side, any pair across the overlap is right
	GetClosestPoints( first, Segment( Vec3( 2.0f, 1.0f, 0.0f ), Vec3( 6.0f, 1.0f, 0.0f ) ), onFirst, onSecond );
	EXPECT_NEAR( onFirst.Distance( onSecond ), 1.0f, 1e-6f );
	EXPECT_GE( onFirst.x, 2.0f - 1e-6f );

	// Note: One after the other in a line, the facing ends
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

	// Note: Through the plane beside the triangle is not through it
	GetClosestPoints( Segment( Vec3( 6.0f, 1.0f, -2.0f ), Vec3( 6.0f, 1.0f, 2.0f ) ), triangle, onSegment, onTriangle );
	EXPECT_TRUE( IsClose( onSegment, Vec3( 6.0f, 1.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( onTriangle, triangle.b, 1e-6f ) );
}

TEST( ClosestPointTests, ASegmentBesideATriangleIsNearestAtAnEndOrAnEdge )
{
	const Triangle triangle( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 4.0f, 0.0f, 0.0f ), Vec3( 0.0f, 4.0f, 0.0f ) );
	Vec3           onSegment;
	Vec3           onTriangle;

	// Note: Flat above the face, an end is nearest
	GetClosestPoints( Segment( Vec3( 1.0f, 1.0f, 2.0f ), Vec3( 1.0f, 1.0f, 5.0f ) ), triangle, onSegment, onTriangle );
	EXPECT_TRUE( IsClose( onSegment, Vec3( 1.0f, 1.0f, 2.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( onTriangle, Vec3( 1.0f, 1.0f, 0.0f ), 1e-6f ) );

	// Note: Across an edge, below and beyond it, the edge is nearest
	GetClosestPoints( Segment( Vec3( 2.0f, -1.0f, -3.0f ), Vec3( 2.0f, -1.0f, 3.0f ) ), triangle, onSegment, onTriangle );
	EXPECT_TRUE( IsClose( onSegment, Vec3( 2.0f, -1.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( onTriangle, Vec3( 2.0f, 0.0f, 0.0f ), 1e-6f ) );

	// Note: In its plane and inside it, they touch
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

	// Note: Starting inside, the start is the answer
	GetClosestPoints( Segment( Vec3( 0.2f, 0.0f, 0.0f ), Vec3( 3.0f, 0.0f, 0.0f ) ), box, onSegment, onBox );
	EXPECT_TRUE( IsClose( onSegment, Vec3( 0.2f, 0.0f, 0.0f ), 1e-6f ) );
}

TEST( ClosestPointTests, ASegmentBesideABoxFindsTheNearestEdge )
{
	// Note: Crossing over the box's top front edge, a little above and in front of it
	const AxisAlignedBox box( Vec3::V_Zero, Vec3::V_One );
	Vec3                 onSegment;
	Vec3                 onBox;
	GetClosestPoints( Segment( Vec3( -3.0f, 2.0f, 2.0f ), Vec3( 3.0f, 2.0f, 2.0f ) ), box, onSegment, onBox );
	EXPECT_NEAR( onSegment.Distance( onBox ), sqrtf( 2.0f ), 1e-5f );
	EXPECT_NEAR( onBox.y, 1.0f, 1e-6f );
	EXPECT_NEAR( onBox.z, 1.0f, 1e-6f );

	// Note: A segment that is a point, and one parallel to a face
	GetClosestPoints( Segment( Vec3( 3.0f, 0.0f, 0.0f ), Vec3( 3.0f, 0.0f, 0.0f ) ), box, onSegment, onBox );
	EXPECT_TRUE( IsClose( onBox, Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );
	GetClosestPoints( Segment( Vec3( -0.5f, 3.0f, 0.0f ), Vec3( 0.5f, 3.0f, 0.0f ) ), box, onSegment, onBox );
	EXPECT_NEAR( onSegment.Distance( onBox ), 2.0f, 1e-6f );
}
