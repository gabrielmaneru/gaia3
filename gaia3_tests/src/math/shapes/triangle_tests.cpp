#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/triangle.h>

TEST( TriangleTests, TheNormalFacesTheSideItsCornersTurnCounterclockwiseFrom )
{
	const Triangle triangle( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 3.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( triangle.GetNormal(), Vec3( 0.0f, 0.0f, 1.0f ), 1e-6f ) );
	EXPECT_FLOAT_EQ( triangle.GetArea(), 3.0f );

	const Triangle reversed( triangle.a, triangle.c, triangle.b );
	EXPECT_TRUE( IsClose( reversed.GetNormal(), Vec3( 0.0f, 0.0f, -1.0f ), 1e-6f ) );
	EXPECT_FLOAT_EQ( reversed.GetArea(), 3.0f );
}

TEST( TriangleTests, ATriangleWithNoAreaHasNoNormal )
{
	const Triangle inLine( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 1.0f ), Vec3( 3.0f, 3.0f, 3.0f ) );
	EXPECT_TRUE( inLine.GetNormal() == Vec3::V_Zero );
	EXPECT_FLOAT_EQ( inLine.GetArea(), 0.0f );
	EXPECT_TRUE( Triangle().GetNormal() == Vec3::V_Zero );
}

TEST( TriangleTests, EveryCornerMovesWithTheMatrix )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 4.0f, 0.0f, -1.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 15.0f, 25.0f, 35.0f ) ) ) * MakeScale( Vec3( 2.0f, 1.0f, 3.0f ) );
	const Triangle triangle( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ) );
	const Triangle moved = triangle.Transformed( matrix );
	EXPECT_TRUE( IsClose( moved.a, TransformPoint( matrix, triangle.a ), 1e-5f ) );
	EXPECT_TRUE( IsClose( moved.b, TransformPoint( matrix, triangle.b ), 1e-5f ) );
	EXPECT_TRUE( IsClose( moved.c, TransformPoint( matrix, triangle.c ), 1e-5f ) );
}
