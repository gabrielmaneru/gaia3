#include "testAsserts.h"

#include <gtest/gtest.h>

#include <core/math/mathHelpers.h>
#include <core/system/types.h>

TEST( MathHelpersTests, ToRadiansConvertsKnownAngles )
{
	EXPECT_FLOAT_EQ( ToRadians( 0.0f ), 0.0f );
	EXPECT_FLOAT_EQ( ToRadians( 180.0f ), 3.14159265f );
	EXPECT_FLOAT_EQ( ToRadians( -90.0f ), -1.57079633f );
}

TEST( MathHelpersTests, ToDegreesConvertsKnownAngles )
{
	EXPECT_FLOAT_EQ( ToDegrees( 0.0f ), 0.0f );
	EXPECT_FLOAT_EQ( ToDegrees( 3.14159265f ), 180.0f );
}

TEST( MathHelpersTests, AngleConversionsAreInverses )
{
	EXPECT_NEAR( ToDegrees( ToRadians( 37.5f ) ), 37.5f, 1e-4f );
}

TEST( MathHelpersTests, ClampLimitsToTheRange )
{
	EXPECT_FLOAT_EQ( Clamp( -5.0f, 0.0f, 1.0f ), 0.0f );
	EXPECT_FLOAT_EQ( Clamp( 5.0f, 0.0f, 1.0f ), 1.0f );
	EXPECT_FLOAT_EQ( Clamp( 0.25f, 0.0f, 1.0f ), 0.25f );
}

TEST( MathHelpersTests, ClampTakesOtherTypes )
{
	EXPECT_EQ( Clamp( -3, 0, 5 ), 0 );
	EXPECT_EQ( Clamp( 8, 0, 5 ), 5 );
	EXPECT_DOUBLE_EQ( Clamp( 0.1, 0.0, 1.0 ), 0.1 );
}

TEST( MathHelpersTests, ClampKeepsValuesOnTheBounds )
{
	EXPECT_FLOAT_EQ( Clamp( 0.0f, 0.0f, 1.0f ), 0.0f );
	EXPECT_FLOAT_EQ( Clamp( 1.0f, 0.0f, 1.0f ), 1.0f );
}

TEST( MathHelpersTests, RampMapsTheRangeToZeroOne )
{
	EXPECT_FLOAT_EQ( Ramp( 2.0f, 2.0f, 6.0f ), 0.0f );
	EXPECT_FLOAT_EQ( Ramp( 3.0f, 2.0f, 6.0f ), 0.25f );
	EXPECT_FLOAT_EQ( Ramp( 6.0f, 2.0f, 6.0f ), 1.0f );
}

TEST( MathHelpersTests, RampClampsOutsideTheRange )
{
	EXPECT_FLOAT_EQ( Ramp( -10.0f, 2.0f, 6.0f ), 0.0f );
	EXPECT_FLOAT_EQ( Ramp( 10.0f, 2.0f, 6.0f ), 1.0f );
}

TEST( MathHelpersTests, SmoothStepStartsAndEndsSlowly )
{
	EXPECT_EQ( SmoothStep( 0.0f ), 0.0f );
	EXPECT_FLOAT_EQ( SmoothStep( 0.5f ), 0.5f );
	EXPECT_EQ( SmoothStep( 1.0f ), 1.0f );
	EXPECT_LT( SmoothStep( 0.1f ), 0.05f );
	EXPECT_GT( SmoothStep( 0.9f ), 0.95f );

	// Note: Clamped outside the range
	EXPECT_EQ( SmoothStep( -1.0f ), 0.0f );
	EXPECT_EQ( SmoothStep( 2.0f ), 1.0f );
}

TEST( MathHelpersTests, RampAssertsForEmptyOrInvertedRanges )
{
	ExpectAsserts expected( 2 );
	Ramp( 5.0f, 2.0f, 2.0f );
	Ramp( 5.0f, 6.0f, 2.0f );
}

TEST( MathHelpersTests, IsCloseChecksEveryComponent )
{
	const Vec3 a3( 1.0f, 2.0f, 3.0f );
	EXPECT_TRUE( IsClose( a3, Vec3( 1.05f, 1.95f, 3.05f ), 0.1f ) );
	EXPECT_FALSE( IsClose( a3, Vec3( 1.5f, 2.0f, 3.0f ), 0.1f ) );
	EXPECT_FALSE( IsClose( a3, Vec3( 1.0f, 2.5f, 3.0f ), 0.1f ) );
	EXPECT_FALSE( IsClose( a3, Vec3( 1.0f, 2.0f, 3.5f ), 0.1f ) );

	const Vec4 a4( 1.0f, 2.0f, 3.0f, 4.0f );
	EXPECT_TRUE( IsClose( a4, Vec4( 1.05f, 2.0f, 3.0f, 4.05f ), 0.1f ) );
	EXPECT_FALSE( IsClose( a4, Vec4( 1.0f, 2.0f, 3.0f, 4.5f ), 0.1f ) );
}

TEST( MathHelpersTests, MinAndMaxPickTheSmallerAndLarger )
{
	EXPECT_EQ( Min( 3, 7 ), 3 );
	EXPECT_EQ( Max( 3, 7 ), 7 );
	EXPECT_FLOAT_EQ( Min( -1.5f, -2.5f ), -2.5f );
	EXPECT_FLOAT_EQ( Max( -1.5f, -2.5f ), -1.5f );

	const u64 count = 12;
	const u32 limit = 8;
	EXPECT_EQ( Min<u64>( count, limit ), 8u );
}

TEST( MathHelpersTests, VectorMinAndMaxGoComponentByComponent )
{
	EXPECT_TRUE( Min( Vec2( 1.0f, 5.0f ), Vec2( 3.0f, 2.0f ) ) == Vec2( 1.0f, 2.0f ) );
	EXPECT_TRUE( Max( Vec2( 1.0f, 5.0f ), Vec2( 3.0f, 2.0f ) ) == Vec2( 3.0f, 5.0f ) );

	EXPECT_TRUE( Min( Vec3( 1.0f, -2.0f, 3.0f ), Vec3( 0.0f, 4.0f, 3.0f ) ) == Vec3( 0.0f, -2.0f, 3.0f ) );
	EXPECT_TRUE( Max( Vec3( 1.0f, -2.0f, 3.0f ), Vec3( 0.0f, 4.0f, 3.0f ) ) == Vec3( 1.0f, 4.0f, 3.0f ) );

	EXPECT_TRUE( Min( Vec4( 1.0f, 2.0f, 3.0f, 4.0f ), Vec4( 4.0f, 3.0f, 2.0f, 1.0f ) ) == Vec4( 1.0f, 2.0f, 2.0f, 1.0f ) );
	EXPECT_TRUE( Max( Vec4( 1.0f, 2.0f, 3.0f, 4.0f ), Vec4( 4.0f, 3.0f, 2.0f, 1.0f ) ) == Vec4( 4.0f, 3.0f, 3.0f, 4.0f ) );
}

TEST( MathHelpersTests, MatricesAreCloseWhenEveryElementIs )
{
	Matrix44 other = Matrix44::V_Identity;
	other.Set( 3, 1, 1e-4f );
	EXPECT_TRUE( IsClose( other, Matrix44::V_Identity, 1e-3f ) );
	EXPECT_FALSE( IsClose( other, Matrix44::V_Identity, 1e-5f ) );
}

TEST( MathHelpersTests, AnglesTakeTheNearestWholeTurn )
{
	EXPECT_FLOAT_EQ( GetNearestTurn( 355.0f, 0.0f ), -5.0f );
	EXPECT_FLOAT_EQ( GetNearestTurn( -170.0f, 170.0f ), 190.0f );
	EXPECT_FLOAT_EQ( GetNearestTurn( 20.0f, 10.0f ), 20.0f );
	EXPECT_TRUE( IsClose( GetNearestTurn( Vec3( 350.0f, 0.0f, -720.0f ), Vec3::V_Zero ), Vec3( -10.0f, 0.0f, 0.0f ), 1e-4f ) );

	EXPECT_TRUE( IsSameAngle( 360.0f, 0.0f, 1e-4f ) );
	EXPECT_TRUE( IsSameAngle( -270.0f, 90.0f, 1e-4f ) );
	EXPECT_FALSE( IsSameAngle( 180.0f, 0.0f, 1e-4f ) );
}

TEST( MathHelpersTests, AGridStepIsAPowerOfTenWithEnoughLines )
{
	EXPECT_FLOAT_EQ( GetGridStep( 20.0f, 10.0f ), 1.0f );
	EXPECT_FLOAT_EQ( GetGridStep( 99.0f, 10.0f ), 1.0f );
	EXPECT_FLOAT_EQ( GetGridStep( 100.0f, 10.0f ), 10.0f );
	EXPECT_NEAR( GetGridStep( 0.5f, 10.0f ), 0.01f, 1e-7f );
}
