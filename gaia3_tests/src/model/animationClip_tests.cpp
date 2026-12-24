#include "testHelpers.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/animationClip.h>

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

} // namespace

TEST( AnimationClipTests, ACurveHoldsItsEndsAndItsDefaultWithoutKeys )
{
	EXPECT_FLOAT_EQ( MakeCurve( {} ).Sample( 5 ), 7.0f );

	const AnimationClip::Curve curve = MakeCurve( { AnimationClip::Key{ kSecond, 2.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ 2 * kSecond, 4.0f, AnimationClip::Key::kLinear } } );
	EXPECT_FLOAT_EQ( curve.Sample( 0 ), 2.0f );
	EXPECT_FLOAT_EQ( curve.Sample( 3 * kSecond ), 4.0f );
}

TEST( AnimationClipTests, LinearKeysAreJoinedByStraightLines )
{
	const AnimationClip::Curve curve = MakeCurve( { AnimationClip::Key{ 0, 2.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ kSecond, 4.0f, AnimationClip::Key::kLinear } } );
	EXPECT_FLOAT_EQ( curve.Sample( kSecond / 4 ), 2.5f );
}

TEST( AnimationClipTests, ConstantKeysHoldOrJumpToTheNext )
{
	const AnimationClip::Curve held = MakeCurve( { AnimationClip::Key{ 0, 2.0f, AnimationClip::Key::kConstant }, AnimationClip::Key{ kSecond, 4.0f, AnimationClip::Key::kConstant } } );
	EXPECT_FLOAT_EQ( held.Sample( kSecond / 2 ), 2.0f );

	const AnimationClip::Curve next = MakeCurve( { AnimationClip::Key{ 0, 2.0f, AnimationClip::Key::kConstant | AnimationClip::Key::kConstantNext }, AnimationClip::Key{ kSecond, 4.0f, AnimationClip::Key::kConstant } } );
	EXPECT_FLOAT_EQ( next.Sample( kSecond / 2 ), 4.0f );
}

TEST( AnimationClipTests, CubicKeysFollowTheirStoredSlopes )
{
	// Note: With flat slopes the curve starts and ends slowly, so at a quarter of the time it is less than a quarter of the way
	const i32                  flags = AnimationClip::Key::kCubic | AnimationClip::Key::kTangentUser;
	const AnimationClip::Curve flat  = MakeCurve( { AnimationClip::Key{ 0, 0.0f, flags }, AnimationClip::Key{ kSecond, 1.0f, flags } } );
	EXPECT_NEAR( flat.Sample( kSecond / 2 ), 0.5f, 1e-6f );
	EXPECT_NEAR( flat.Sample( kSecond / 4 ), 0.15625f, 1e-6f );

	const AnimationClip::Curve straight = MakeCurve( { AnimationClip::Key{ 0, 0.0f, flags, { 1.0f, 1.0f, 0.0f, 0.0f } }, AnimationClip::Key{ kSecond, 1.0f, flags } } );
	EXPECT_NEAR( straight.Sample( kSecond / 4 ), 0.25f, 1e-6f );
}

TEST( AnimationClipTests, AutoCubicKeysRunThroughTheirNeighborsAndClampedPeaksDontOvershoot )
{
	const i32                  flags  = AnimationClip::Key::kCubic;
	const AnimationClip::Curve rising = MakeCurve( { AnimationClip::Key{ 0, 0.0f, flags }, AnimationClip::Key{ kSecond, 1.0f, flags }, AnimationClip::Key{ 2 * kSecond, 2.0f, flags } } );
	EXPECT_FLOAT_EQ( rising.Sample( kSecond ), 1.0f );
	EXPECT_GT( rising.Sample( kSecond + kSecond / 4 ), 1.0f );

	const i32                  clamped = AnimationClip::Key::kCubic | AnimationClip::Key::kTangentClamp;
	const AnimationClip::Curve peak    = MakeCurve( { AnimationClip::Key{ 0, 0.0f, clamped }, AnimationClip::Key{ kSecond, 1.0f, clamped }, AnimationClip::Key{ 2 * kSecond, 0.0f, clamped } } );
	for( i64 time = 0; time <= 2 * kSecond; time += kSecond / 10 )
	{
		EXPECT_LE( peak.Sample( time ), 1.0f + 1e-6f ) << time;
	}
}

TEST( AnimationClipTests, AChannelTakesItsDefaultWhereAPartHasNoCurve )
{
	AnimationClip::Channel channel;
	channel.defaultValue = Vec3( 1.0f, 2.0f, 3.0f );
	channel.curves[1]    = MakeCurve( { AnimationClip::Key{ 0, 5.0f, AnimationClip::Key::kLinear } } );
	EXPECT_TRUE( IsClose( channel.Sample( 0 ), Vec3( 1.0f, 5.0f, 3.0f ), 1e-6f ) );
}

namespace
{
AnimationClip::Curve MakeWave()
{
	const i32 flags = AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto;
	return MakeCurve( { AnimationClip::Key{ 0, 0.0f, flags }, AnimationClip::Key{ kSecond, 2.0f, flags }, AnimationClip::Key{ 2 * kSecond, 1.0f, flags }, AnimationClip::Key{ 3 * kSecond, 4.0f, flags }, AnimationClip::Key{ 4 * kSecond, 3.0f, flags } } );
}
} // namespace

TEST( AnimationClipTests, KeySlopesAreTheOnesTheCurveFollows )
{
	const AnimationClip::Curve curve  = MakeWave();
	const i64                  step   = kSecond / 10000;
	const double               after  = ( curve.Sample( 2 * kSecond + step ) - curve.Sample( 2 * kSecond ) ) / ( static_cast<double>( step ) / kSecond );
	const double               before = ( curve.Sample( 2 * kSecond ) - curve.Sample( 2 * kSecond - step ) ) / ( static_cast<double>( step ) / kSecond );
	EXPECT_NEAR( curve.GetLeavingSlope( 2 ), after, 1e-2 );
	EXPECT_NEAR( curve.GetArrivingSlope( 2 ), before, 1e-2 );
	EXPECT_EQ( curve.GetLeavingSlope( 9 ), 0.0 );
}

TEST( AnimationLibraryTests, ClipsAreFoundByName )
{
	AnimationLibrary library;
	EXPECT_TRUE( library.IsEmpty() );

	library.clips.resize( 2 );
	library.clips[0].name = "idle";
	library.clips[1].name = "slide";
	EXPECT_EQ( library.FindClip( "slide" ), &library.clips[1] );
	EXPECT_EQ( library.FindClip( "walk" ), nullptr );
	EXPECT_FALSE( library.IsEmpty() );
}
