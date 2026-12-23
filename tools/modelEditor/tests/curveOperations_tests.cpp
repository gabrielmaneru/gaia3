#include "curveOperations.h"
#include "testAsserts.h"

#include <gtest/gtest.h>

#include <vector>

namespace
{
constexpr i64 kSecond = AnimationClip::kTicksPerSecond;

AnimationClip::Curve MakeCurve( const std::vector<AnimationClip::Key>& keys )
{
	AnimationClip::Curve curve;
	curve.defaultValue = 7.0f;
	curve.keys         = keys;
	return curve;
}

AnimationClip::Curve MakeWave()
{
	const i32 flags = AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto;
	return MakeCurve( { AnimationClip::Key{ 0, 0.0f, flags }, AnimationClip::Key{ kSecond, 2.0f, flags }, AnimationClip::Key{ 2 * kSecond, 1.0f, flags }, AnimationClip::Key{ 3 * kSecond, 4.0f, flags }, AnimationClip::Key{ 4 * kSecond, 3.0f, flags } } );
}

std::vector<float> SampleEvery( const AnimationClip::Curve& curve, i64 from, i64 to )
{
	std::vector<float> values;
	for( i64 time = from; time <= to; time += kSecond / 20 )
	{
		values.push_back( curve.Sample( time ) );
	}
	return values;
}
} // namespace

TEST( CurveOperationsTests, SettingAKeysSlopesOnlyChangesTheCurveAroundIt )
{
	AnimationClip::Curve     curve  = MakeWave();
	const std::vector<float> first  = SampleEvery( curve, 0, kSecond );
	const std::vector<float> last   = SampleEvery( curve, 3 * kSecond, 4 * kSecond );
	const std::vector<float> middle = SampleEvery( curve, kSecond, 3 * kSecond );

	CurveOperations::SetSlopes( curve, 2, 3.0, -2.0 );
	EXPECT_NEAR( curve.GetArrivingSlope( 2 ), 3.0, 1e-6 );
	EXPECT_NEAR( curve.GetLeavingSlope( 2 ), -2.0, 1e-6 );
	EXPECT_TRUE( ( curve.keys[2].flags & AnimationClip::Key::kTangentUser ) != 0 );
	const std::vector<float> newFirst = SampleEvery( curve, 0, kSecond );
	const std::vector<float> newLast  = SampleEvery( curve, 3 * kSecond, 4 * kSecond );
	for( u64 i = 0; i < first.size(); ++i )
	{
		EXPECT_NEAR( newFirst[i], first[i], 1e-5f ) << i;
		EXPECT_NEAR( newLast[i], last[i], 1e-5f ) << i;
	}
	EXPECT_NE( SampleEvery( curve, kSecond, 3 * kSecond ), middle );

	CurveOperations::SetAutoSlopes( curve, 2 );
	EXPECT_NEAR( curve.GetLeavingSlope( 2 ), MakeWave().GetLeavingSlope( 2 ), 1e-6 );
	EXPECT_NEAR( curve.GetArrivingSlope( 2 ), MakeWave().GetArrivingSlope( 2 ), 1e-6 );
}

TEST( CurveOperationsTests, InsertingAKeyKeepsTheCurvesShape )
{
	AnimationClip::Curve     curve  = MakeWave();
	const std::vector<float> before = SampleEvery( curve, -kSecond, 5 * kSecond );
	const u64                index  = CurveOperations::InsertKey( curve, kSecond + kSecond / 3 );
	EXPECT_EQ( index, 2u );
	ASSERT_EQ( curve.keys.size(), 6u );
	const std::vector<float> after = SampleEvery( curve, -kSecond, 5 * kSecond );
	for( u64 i = 0; i < before.size(); ++i )
	{
		EXPECT_NEAR( after[i], before[i], 1e-3f ) << i;
	}

	EXPECT_EQ( CurveOperations::InsertKey( curve, kSecond ), 1u );
	EXPECT_EQ( CurveOperations::InsertKey( curve, 6 * kSecond ), 6u );
	EXPECT_FLOAT_EQ( curve.keys[6].value, 3.0f );
}

TEST( CurveOperationsTests, InsertingIntoLinearAndConstantSpansKeepsThem )
{
	AnimationClip::Curve linear = MakeCurve( { AnimationClip::Key{ 0, 0.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ kSecond, 4.0f, AnimationClip::Key::kLinear } } );
	CurveOperations::InsertKey( linear, kSecond / 4 );
	EXPECT_FLOAT_EQ( linear.keys[1].value, 1.0f );
	EXPECT_NEAR( linear.Sample( kSecond / 2 ), 2.0f, 1e-5f );

	const i32            next     = AnimationClip::Key::kConstant | AnimationClip::Key::kConstantNext;
	AnimationClip::Curve constant = MakeCurve( { AnimationClip::Key{ 0, 0.0f, next }, AnimationClip::Key{ kSecond, 4.0f, next }, AnimationClip::Key{ 2 * kSecond, 8.0f, next } } );
	CurveOperations::InsertKey( constant, kSecond + kSecond / 2 );
	EXPECT_FLOAT_EQ( constant.Sample( kSecond / 2 ), 4.0f );
	EXPECT_TRUE( ( constant.keys[0].flags & AnimationClip::Key::kConstantNext ) != 0 );
}

TEST( CurveOperationsTests, InterpolationCanBeChangedPerKey )
{
	AnimationClip::Curve curve = MakeWave();
	CurveOperations::SetInterpolation( curve, 1, AnimationClip::Key::kConstant );
	EXPECT_EQ( CurveOperations::GetInterpolation( curve, 1 ), AnimationClip::Key::kConstant );
	EXPECT_FLOAT_EQ( curve.Sample( kSecond + kSecond / 2 ), 2.0f );

	CurveOperations::SetInterpolation( curve, 1, AnimationClip::Key::kLinear );
	EXPECT_EQ( CurveOperations::GetInterpolation( curve, 1 ), AnimationClip::Key::kLinear );
	EXPECT_FLOAT_EQ( curve.Sample( kSecond + kSecond / 2 ), 1.5f );

	CurveOperations::SetInterpolation( curve, 1, AnimationClip::Key::kCubic );
	EXPECT_EQ( CurveOperations::GetInterpolation( curve, 1 ), AnimationClip::Key::kCubic );
	EXPECT_NEAR( curve.Sample( kSecond + kSecond / 2 ), MakeWave().Sample( kSecond + kSecond / 2 ), 1e-6f );
}

TEST( CurveOperationsTests, MovedKeysStayBetweenTheirNeighbors )
{
	AnimationClip::Curve curve = MakeWave();
	ASSERT_TRUE( CurveOperations::MoveKey( curve, 2, 10 * kSecond, 5.0f ) );
	EXPECT_EQ( curve.keys[2].time, 3 * kSecond - 1 );
	EXPECT_FLOAT_EQ( curve.keys[2].value, 5.0f );
	ASSERT_TRUE( CurveOperations::MoveKey( curve, 0, -kSecond, 1.0f ) );
	EXPECT_EQ( curve.keys[0].time, -kSecond );
	EXPECT_FALSE( CurveOperations::MoveKey( curve, 7, 0, 0.0f ) );
}
