#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/segment.h>

TEST( SegmentTests, PointsGoFromAToB )
{
	const Segment segment( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 4.0f, 3.0f ) );
	EXPECT_TRUE( segment.GetPoint( 0.0f ) == segment.a );
	EXPECT_TRUE( segment.GetPoint( 1.0f ) == segment.b );
	EXPECT_TRUE( IsClose( segment.GetPoint( 0.5f ), Vec3( 1.0f, 2.0f, 1.5f ), 1e-6f ) );
	EXPECT_FLOAT_EQ( segment.GetLength(), 5.0f );
	EXPECT_FLOAT_EQ( segment.GetLengthSq(), 25.0f );

	// Note: Past an end, the point is still on the same line
	EXPECT_TRUE( IsClose( segment.GetPoint( 2.0f ), Vec3( 1.0f, 8.0f, 6.0f ), 1e-6f ) );
}

TEST( SegmentTests, ASegmentWithItsEndsTogetherHasNoLength )
{
	const Segment segment( Vec3::V_One, Vec3::V_One );
	EXPECT_FLOAT_EQ( segment.GetLength(), 0.0f );
	EXPECT_TRUE( segment.GetPoint( 0.5f ) == Vec3::V_One );
	EXPECT_FLOAT_EQ( Segment().GetLength(), 0.0f );
}

TEST( SegmentTests, BothEndsMoveWithTheMatrix )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 0.0f, 1.0f, 0.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) ) ) * MakeScale( Vec3( 3.0f, 1.0f, 2.0f ) );
	const Segment  segment( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( -1.0f, 0.0f, 2.0f ) );
	const Segment  moved = segment.Transformed( matrix );
	EXPECT_TRUE( IsClose( moved.a, TransformPoint( matrix, segment.a ), 1e-5f ) );
	EXPECT_TRUE( IsClose( moved.b, TransformPoint( matrix, segment.b ), 1e-5f ) );
}
