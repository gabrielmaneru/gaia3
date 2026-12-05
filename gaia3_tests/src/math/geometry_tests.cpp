#include <gtest/gtest.h>

#include <math/geometry.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>

#include <cmath>

TEST( GeometryTests, ASegmentIsAsFarAsItsNearestPoint )
{
	const Vec2 a( 0.0f, 0.0f );
	const Vec2 b( 10.0f, 0.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec2( 5.0f, 3.0f ), a, b ), 9.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec2( -3.0f, 4.0f ), a, b ), 25.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec2( 13.0f, 0.0f ), a, b ), 9.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec2( 1.0f, 1.0f ), a, a ), 2.0f );
}

TEST( GeometryTests, DistanceToASegmentIn3DIsToItsNearestPoint )
{
	const Vec3 a( 0.0f, 0.0f, 0.0f );
	const Vec3 b( 0.0f, 10.0f, 0.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec3( 3.0f, 5.0f, 4.0f ), a, b ), 25.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec3( 0.0f, -2.0f, 0.0f ), a, b ), 4.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec3( 0.0f, 13.0f, 4.0f ), a, b ), 25.0f );
	EXPECT_FLOAT_EQ( GetDistanceToSegmentSq( Vec3( 1.0f, 2.0f, 2.0f ), a, a ), 9.0f );
}

TEST( GeometryTests, BarycentricWeightsGiveThePointBack )
{
	const Vec2 a( 0.0f, 0.0f );
	const Vec2 b( 4.0f, 0.0f );
	const Vec2 c( 0.0f, 4.0f );

	Vec3 weights;
	ASSERT_TRUE( GetBarycentric( a, b, c, Vec2( 1.0f, 2.0f ), weights ) );
	EXPECT_TRUE( IsClose( weights, Vec3( 0.25f, 0.25f, 0.5f ), 1e-6f ) );

	// Note: Outside, one weight goes negative
	ASSERT_TRUE( GetBarycentric( a, b, c, Vec2( 4.0f, 4.0f ), weights ) );
	EXPECT_LT( weights.x, 0.0f );

	EXPECT_FALSE( GetBarycentric( a, b, Vec2( 8.0f, 0.0f ), Vec2( 1.0f, 1.0f ), weights ) );
}

TEST( GeometryTests, APolygonsNormalFollowsItsWinding )
{
	const std::vector<Vec3> square = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	EXPECT_TRUE( IsClose( GetPolygonNormal( square ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-6f ) );

	const std::vector<Vec3> reversed( square.rbegin(), square.rend() );
	EXPECT_TRUE( IsClose( GetPolygonNormal( reversed ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-6f ) );

	const std::vector<Vec3> line = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ) };
	EXPECT_TRUE( GetPolygonNormal( line ) == Vec3::V_Zero );
}

TEST( GeometryTests, ACornerMeasuresTheAngleBetweenItsSides )
{
	EXPECT_NEAR( GetCornerAngle( Vec3( 1.0f, 0.0f, 0.0f ), Vec3::V_Zero, Vec3( 0.0f, 1.0f, 0.0f ) ), ToRadians( 90.0f ), 1e-6f );
	EXPECT_NEAR( GetCornerAngle( Vec3( 1.0f, 0.0f, 0.0f ), Vec3::V_Zero, Vec3( -2.0f, 0.0f, 0.0f ) ), ToRadians( 180.0f ), 1e-6f );
	EXPECT_NEAR( GetCornerAngle( Vec3( 1.0f, 0.0f, 0.0f ), Vec3::V_Zero, Vec3( 1.0f, 1.0f, 0.0f ) ), ToRadians( 45.0f ), 1e-6f );
}

TEST( GeometryTests, TheCentroidIsTheAverage )
{
	EXPECT_TRUE( IsClose( GetCentroid( { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 4.0f, 2.0f ) } ), Vec3( 2.0f / 3.0f, 4.0f / 3.0f, 2.0f / 3.0f ), 1e-6f ) );
	EXPECT_TRUE( GetCentroid( {} ) == Vec3::V_Zero );
}

TEST( GeometryTests, AConvexPolygonTurnsOneWayRound )
{
	const Vec3              up = Vec3( 0.0f, 0.0f, 1.0f );
	const std::vector<Vec3> square = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	EXPECT_TRUE( IsConvexPolygon( square, up ) );

	// Note: A dart, its third corner pushed in
	const std::vector<Vec3> dart = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.5f, 0.0f ), Vec3( 1.0f, 2.0f, 0.0f ) };
	EXPECT_FALSE( IsConvexPolygon( dart, up ) );

	const std::vector<Vec3> straight = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ) };
	EXPECT_TRUE( IsConvexPolygon( straight, up ) );
	EXPECT_FALSE( IsConvexPolygon( { Vec3::V_Zero, Vec3::V_One }, up ) );
}

TEST( GeometryTests, PlanarCoordinatesFollowSlantedEdges )
{
	const Vec3 origin( 1.0f, 1.0f, 1.0f );
	const Vec3 edge1( 2.0f, 0.0f, 0.0f );
	const Vec3 edge2( 1.0f, 1.0f, 0.0f );

	Vec2 coordinates;
	ASSERT_TRUE( GetPlanarCoordinates( origin, edge1, edge2, origin + edge1 * Scalar( 0.25f ) + edge2 * Scalar( 3.0f ), coordinates ) );
	EXPECT_TRUE( IsClose( coordinates, Vec2( 0.25f, 3.0f ), 1e-5f ) );

	EXPECT_FALSE( GetPlanarCoordinates( origin, edge1, edge1 * Scalar( -2.0f ), origin, coordinates ) );
}

TEST( GeometryTests, NormalsStayAtRightAnglesUnderStretching )
{
	// Note: Stretched along X, a slope's normal leans toward Y
	const Matrix44 stretch = MakeScale( Vec3( 2.0f, 1.0f, 1.0f ) );
	Matrix33       normalMatrix;
	ASSERT_TRUE( GetNormalMatrix( stretch, normalMatrix ) );

	const Vec3 surface = TransformDirection( stretch, Vec3( 1.0f, -1.0f, 0.0f ) );
	const Vec3 normal  = normalMatrix * Vec3( 1.0f, 1.0f, 0.0f );
	EXPECT_NEAR( Dot( surface, normal ), 0.0f, 1e-6f );

	EXPECT_FALSE( GetNormalMatrix( MakeScale( Vec3( 1.0f, 0.0f, 1.0f ) ), normalMatrix ) );
}

TEST( GeometryTests, PerpendicularAxesMakeARightHandedBasis )
{
	for( const Vec3& axis : { Vec3( 0.0f, 1.0f, 0.0f ), Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 0.0f, -1.0f, 0.0f ) } )
	{
		const Vec3 y = axis.Normalized();
		Vec3       x;
		Vec3       z;
		GetPerpendicularAxes( axis, x, z );
		EXPECT_NEAR( x.LengthSq(), 1.0f, 1e-5f );
		EXPECT_NEAR( z.LengthSq(), 1.0f, 1e-5f );
		EXPECT_NEAR( Dot( x, y ), 0.0f, 1e-5f );
		EXPECT_NEAR( Dot( z, y ), 0.0f, 1e-5f );
		EXPECT_TRUE( IsClose( Cross( x, y ), z, 1e-5f ) );
	}
}
