#include <gtest/gtest.h>

#include <core/math/geometry/polygon.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>

#include <cmath>

TEST( PolygonTests, ASegmentIsAsFarAsItsNearestPoint )
{
	const Vec2 a( 0.0f, 0.0f );
	const Vec2 b( 10.0f, 0.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec2( 5.0f, 3.0f ), a, b ), 9.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec2( -3.0f, 4.0f ), a, b ), 25.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec2( 13.0f, 0.0f ), a, b ), 9.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec2( 1.0f, 1.0f ), a, a ), 2.0f );
}

TEST( PolygonTests, DistanceToASegmentIn3DIsToItsNearestPoint )
{
	const Vec3 a( 0.0f, 0.0f, 0.0f );
	const Vec3 b( 0.0f, 10.0f, 0.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec3( 3.0f, 5.0f, 4.0f ), a, b ), 25.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec3( 0.0f, -2.0f, 0.0f ), a, b ), 4.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec3( 0.0f, 13.0f, 4.0f ), a, b ), 25.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec3( 1.0f, 2.0f, 2.0f ), a, a ), 9.0f );
}

TEST( PolygonTests, BarycentricWeightsGiveThePointBack )
{
	const Vec2 a( 0.0f, 0.0f );
	const Vec2 b( 4.0f, 0.0f );
	const Vec2 c( 0.0f, 4.0f );

	Vec3 weights;
	ASSERT_TRUE( GetBarycentric( a, b, c, Vec2( 1.0f, 2.0f ), weights ) );
	EXPECT_TRUE( IsClose( weights, Vec3( 0.25f, 0.25f, 0.5f ), 1e-6f ) );

	// Note: For a point outside, one of the weights is negative
	ASSERT_TRUE( GetBarycentric( a, b, c, Vec2( 4.0f, 4.0f ), weights ) );
	EXPECT_LT( weights.x, 0.0f );

	EXPECT_FALSE( GetBarycentric( a, b, Vec2( 8.0f, 0.0f ), Vec2( 1.0f, 1.0f ), weights ) );
}

TEST( PolygonTests, APolygonsNormalFollowsItsWinding )
{
	const std::vector<Vec3> square = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	EXPECT_TRUE( IsClose( GetPolygonNormal( square ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-6f ) );

	const std::vector<Vec3> reversed( square.rbegin(), square.rend() );
	EXPECT_TRUE( IsClose( GetPolygonNormal( reversed ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-6f ) );

	const std::vector<Vec3> line = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ) };
	EXPECT_TRUE( GetPolygonNormal( line ) == Vec3::V_Zero );
}

TEST( PolygonTests, ACornerMeasuresTheAngleBetweenItsSides )
{
	EXPECT_NEAR( GetCornerAngle( Vec3( 1.0f, 0.0f, 0.0f ), Vec3::V_Zero, Vec3( 0.0f, 1.0f, 0.0f ) ), ToRadians( 90.0f ), 1e-6f );
	EXPECT_NEAR( GetCornerAngle( Vec3( 1.0f, 0.0f, 0.0f ), Vec3::V_Zero, Vec3( -2.0f, 0.0f, 0.0f ) ), ToRadians( 180.0f ), 1e-6f );
	EXPECT_NEAR( GetCornerAngle( Vec3( 1.0f, 0.0f, 0.0f ), Vec3::V_Zero, Vec3( 1.0f, 1.0f, 0.0f ) ), ToRadians( 45.0f ), 1e-6f );
}

TEST( PolygonTests, TheCentroidIsTheAverage )
{
	EXPECT_TRUE( IsClose( GetCentroid( { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 4.0f, 2.0f ) } ), Vec3( 2.0f / 3.0f, 4.0f / 3.0f, 2.0f / 3.0f ), 1e-6f ) );
	EXPECT_TRUE( GetCentroid( {} ) == Vec3::V_Zero );
}

TEST( PolygonTests, AConvexPolygonTurnsOneWayRound )
{
	const Vec3              up     = Vec3( 0.0f, 0.0f, 1.0f );
	const std::vector<Vec3> square = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	EXPECT_TRUE( IsConvexPolygon( square, up ) );

	// Note: The third corner is pushed in, so the polygon isn't convex
	const std::vector<Vec3> dart = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.5f, 0.0f ), Vec3( 1.0f, 2.0f, 0.0f ) };
	EXPECT_FALSE( IsConvexPolygon( dart, up ) );

	const std::vector<Vec3> straight = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ) };
	EXPECT_TRUE( IsConvexPolygon( straight, up ) );
	EXPECT_FALSE( IsConvexPolygon( { Vec3::V_Zero, Vec3::V_One }, up ) );
}

TEST( PolygonTests, PlanarCoordinatesFollowSlantedEdges )
{
	const Vec3 origin( 1.0f, 1.0f, 1.0f );
	const Vec3 edge1( 2.0f, 0.0f, 0.0f );
	const Vec3 edge2( 1.0f, 1.0f, 0.0f );

	Vec2 coordinates;
	ASSERT_TRUE( GetPlanarCoordinates( origin, edge1, edge2, origin + edge1 * Scalar( 0.25f ) + edge2 * Scalar( 3.0f ), coordinates ) );
	EXPECT_TRUE( IsClose( coordinates, Vec2( 0.25f, 3.0f ), 1e-5f ) );

	EXPECT_FALSE( GetPlanarCoordinates( origin, edge1, edge1 * Scalar( -2.0f ), origin, coordinates ) );
}
