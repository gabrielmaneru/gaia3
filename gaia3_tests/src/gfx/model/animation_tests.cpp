#include "testHelpers.h"

#include <gfx/model/animation.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>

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

Vec3 Apply( const Matrix44& matrix, const Vec3& point )
{
	return Vec3( matrix * Vec4( point, 1.0f ) );
}

} // namespace

TEST( AnimationTests, ACurveHoldsItsEndsAndItsDefaultWithoutKeys )
{
	EXPECT_FLOAT_EQ( MakeCurve( {} ).Sample( 5 ), 7.0f );

	const AnimationClip::Curve curve = MakeCurve( { AnimationClip::Key{ kSecond, 2.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ 2 * kSecond, 4.0f, AnimationClip::Key::kLinear } } );
	EXPECT_FLOAT_EQ( curve.Sample( 0 ), 2.0f );
	EXPECT_FLOAT_EQ( curve.Sample( 3 * kSecond ), 4.0f );
}

TEST( AnimationTests, LinearKeysAreJoinedByStraightLines )
{
	const AnimationClip::Curve curve = MakeCurve( { AnimationClip::Key{ 0, 2.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ kSecond, 4.0f, AnimationClip::Key::kLinear } } );
	EXPECT_FLOAT_EQ( curve.Sample( kSecond / 4 ), 2.5f );
}

TEST( AnimationTests, ConstantKeysHoldOrJumpToTheNext )
{
	const AnimationClip::Curve held = MakeCurve( { AnimationClip::Key{ 0, 2.0f, AnimationClip::Key::kConstant }, AnimationClip::Key{ kSecond, 4.0f, AnimationClip::Key::kConstant } } );
	EXPECT_FLOAT_EQ( held.Sample( kSecond / 2 ), 2.0f );

	const AnimationClip::Curve next = MakeCurve( { AnimationClip::Key{ 0, 2.0f, AnimationClip::Key::kConstant | AnimationClip::Key::kConstantNext }, AnimationClip::Key{ kSecond, 4.0f, AnimationClip::Key::kConstant } } );
	EXPECT_FLOAT_EQ( next.Sample( kSecond / 2 ), 4.0f );
}

TEST( AnimationTests, CubicKeysFollowTheirStoredSlopes )
{
	// Note: Flat slopes ease in and out, a quarter in is less than a quarter of the way
	const i32                  flags = AnimationClip::Key::kCubic | AnimationClip::Key::kTangentUser;
	const AnimationClip::Curve flat  = MakeCurve( { AnimationClip::Key{ 0, 0.0f, flags }, AnimationClip::Key{ kSecond, 1.0f, flags } } );
	EXPECT_NEAR( flat.Sample( kSecond / 2 ), 0.5f, 1e-6f );
	EXPECT_NEAR( flat.Sample( kSecond / 4 ), 0.15625f, 1e-6f );

	const AnimationClip::Curve straight = MakeCurve( { AnimationClip::Key{ 0, 0.0f, flags, { 1.0f, 1.0f, 0.0f, 0.0f } }, AnimationClip::Key{ kSecond, 1.0f, flags } } );
	EXPECT_NEAR( straight.Sample( kSecond / 4 ), 0.25f, 1e-6f );
}

TEST( AnimationTests, AutoCubicKeysRunThroughTheirNeighboursAndClampedPeaksDontOvershoot )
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

TEST( AnimationTests, AChannelTakesItsDefaultWhereAPartHasNoCurve )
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

TEST( AnimationTests, KeySlopesAreTheOnesTheCurveFollows )
{
	const AnimationClip::Curve curve  = MakeWave();
	const i64                  step   = kSecond / 10000;
	const double               after  = ( curve.Sample( 2 * kSecond + step ) - curve.Sample( 2 * kSecond ) ) / ( static_cast<double>( step ) / kSecond );
	const double               before = ( curve.Sample( 2 * kSecond ) - curve.Sample( 2 * kSecond - step ) ) / ( static_cast<double>( step ) / kSecond );
	EXPECT_NEAR( curve.GetLeavingSlope( 2 ), after, 1e-2 );
	EXPECT_NEAR( curve.GetArrivingSlope( 2 ), before, 1e-2 );
	EXPECT_EQ( curve.GetLeavingSlope( 9 ), 0.0 );
}

TEST( AnimationTests, SettingAKeysSlopesOnlyChangesTheCurveAroundIt )
{
	AnimationClip::Curve     curve  = MakeWave();
	const std::vector<float> first  = SampleEvery( curve, 0, kSecond );
	const std::vector<float> last   = SampleEvery( curve, 3 * kSecond, 4 * kSecond );
	const std::vector<float> middle = SampleEvery( curve, kSecond, 3 * kSecond );

	curve.SetSlopes( 2, 3.0, -2.0 );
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

	curve.SetAutoSlopes( 2 );
	EXPECT_NEAR( curve.GetLeavingSlope( 2 ), MakeWave().GetLeavingSlope( 2 ), 1e-6 );
	EXPECT_NEAR( curve.GetArrivingSlope( 2 ), MakeWave().GetArrivingSlope( 2 ), 1e-6 );
}

TEST( AnimationTests, InsertingAKeyKeepsTheCurvesShape )
{
	AnimationClip::Curve     curve  = MakeWave();
	const std::vector<float> before = SampleEvery( curve, -kSecond, 5 * kSecond );
	const u64                index  = curve.InsertKey( kSecond + kSecond / 3 );
	EXPECT_EQ( index, 2u );
	ASSERT_EQ( curve.keys.size(), 6u );
	const std::vector<float> after = SampleEvery( curve, -kSecond, 5 * kSecond );
	for( u64 i = 0; i < before.size(); ++i )
	{
		EXPECT_NEAR( after[i], before[i], 1e-3f ) << i;
	}

	EXPECT_EQ( curve.InsertKey( kSecond ), 1u );
	EXPECT_EQ( curve.InsertKey( 6 * kSecond ), 6u );
	EXPECT_FLOAT_EQ( curve.keys[6].value, 3.0f );
}

TEST( AnimationTests, InsertingIntoLinearAndConstantSpansKeepsThem )
{
	AnimationClip::Curve linear = MakeCurve( { AnimationClip::Key{ 0, 0.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ kSecond, 4.0f, AnimationClip::Key::kLinear } } );
	linear.InsertKey( kSecond / 4 );
	EXPECT_FLOAT_EQ( linear.keys[1].value, 1.0f );
	EXPECT_NEAR( linear.Sample( kSecond / 2 ), 2.0f, 1e-5f );

	const i32            next     = AnimationClip::Key::kConstant | AnimationClip::Key::kConstantNext;
	AnimationClip::Curve constant = MakeCurve( { AnimationClip::Key{ 0, 0.0f, next }, AnimationClip::Key{ kSecond, 4.0f, next }, AnimationClip::Key{ 2 * kSecond, 8.0f, next } } );
	constant.InsertKey( kSecond + kSecond / 2 );
	EXPECT_FLOAT_EQ( constant.Sample( kSecond / 2 ), 4.0f );
	EXPECT_TRUE( ( constant.keys[0].flags & AnimationClip::Key::kConstantNext ) != 0 );
}

TEST( AnimationTests, InterpolationCanBeChangedPerKey )
{
	AnimationClip::Curve curve = MakeWave();
	curve.SetInterpolation( 1, AnimationClip::Key::kConstant );
	EXPECT_EQ( curve.GetInterpolation( 1 ), AnimationClip::Key::kConstant );
	EXPECT_FLOAT_EQ( curve.Sample( kSecond + kSecond / 2 ), 2.0f );

	curve.SetInterpolation( 1, AnimationClip::Key::kLinear );
	EXPECT_EQ( curve.GetInterpolation( 1 ), AnimationClip::Key::kLinear );
	EXPECT_FLOAT_EQ( curve.Sample( kSecond + kSecond / 2 ), 1.5f );

	curve.SetInterpolation( 1, AnimationClip::Key::kCubic );
	EXPECT_EQ( curve.GetInterpolation( 1 ), AnimationClip::Key::kCubic );
	EXPECT_NEAR( curve.Sample( kSecond + kSecond / 2 ), MakeWave().Sample( kSecond + kSecond / 2 ), 1e-6f );
}

TEST( AnimationTests, MovedKeysStayBetweenTheirNeighbours )
{
	AnimationClip::Curve curve = MakeWave();
	ASSERT_TRUE( curve.MoveKey( 2, 10 * kSecond, 5.0f ) );
	EXPECT_EQ( curve.keys[2].time, 3 * kSecond - 1 );
	EXPECT_FLOAT_EQ( curve.keys[2].value, 5.0f );
	ASSERT_TRUE( curve.MoveKey( 0, -kSecond, 1.0f ) );
	EXPECT_EQ( curve.keys[0].time, -kSecond );
	EXPECT_FALSE( curve.MoveKey( 7, 0, 0.0f ) );
}

namespace
{
// Note: A root at 10 along X, and a child 1 up it that the clip slides 4 along X in a second
struct SlidingModel
{
	SkeletonData     skeletonData;
	AnimationLibrary animationLib;
};

AnimationClip::Channel MakeChannel( u32 bone, AnimationClip::Target target, const Vec3& defaultValue )
{
	AnimationClip::Channel channel;
	channel.bone         = bone;
	channel.target       = target;
	channel.defaultValue = defaultValue;
	return channel;
}

SlidingModel MakeSlidingModel()
{
	SlidingModel model;
	model.skeletonData.bones = { BoneData{ "Root", SkeletonData::kNoParent, Transform( Vec3( 10.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) }, BoneData{ "Child", 0, Transform( Vec3( 0.0f, 1.0f, 0.0f ), Quat(), Vec3::V_One ) } };

	AnimationClip::Channel channel = MakeChannel( 1, AnimationClip::Target::Position, Vec3( 0.0f, 1.0f, 0.0f ) );
	channel.curves[0]              = MakeCurve( { AnimationClip::Key{ 0, 0.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ kSecond, 4.0f, AnimationClip::Key::kLinear } } );

	AnimationClip clip;
	clip.name = "slide";
	clip.stop = kSecond;
	clip.layers.push_back( AnimationClip::Layer{ "base", { channel } } );
	model.animationLib.clips.push_back( clip );
	return model;
}
} // namespace

TEST( AnimationLibraryTests, AClipSetsTheLocalsOfTheBonesItAnimates )
{
	const SlidingModel model = MakeSlidingModel();

	Skeleton skeleton;
	model.animationLib.Sample( &model.animationLib.clips[0], 0.5, model.skeletonData, skeleton );
	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( 0 ), Vec3( 10.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( 1 ), Vec3( 2.0f, 1.0f, 0.0f ), 1e-5f ) );

	skeleton.Pose( model.skeletonData );
	EXPECT_TRUE( IsClose( Apply( skeleton.GetObjectMatrix( 1 ), Vec3::V_Zero ), Vec3( 12.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( AnimationLibraryTests, RotationsAreEulerAnglesTurnedInTheirChannelsOrder )
{
	SlidingModel           model    = MakeSlidingModel();
	AnimationClip::Channel rotation = MakeChannel( 0, AnimationClip::Target::Rotation, Vec3( 90.0f, 90.0f, 0.0f ) );
	rotation.rotationOrder          = EulerOrder::ZYX;
	AnimationClip::Channel scale    = MakeChannel( 0, AnimationClip::Target::Scale, Vec3( 2.0f, 3.0f, 4.0f ) );
	model.animationLib.clips[0].layers[0].channels.push_back( rotation );
	model.animationLib.clips[0].layers[0].channels.push_back( scale );

	Skeleton skeleton;
	model.animationLib.Sample( &model.animationLib.clips[0], 0.0, model.skeletonData, skeleton );
	const Vec3 expected = Apply( MakeEulerRotation( Vec3( 90.0f, 90.0f, 0.0f ), EulerOrder::ZYX ), Vec3( 0.0f, 1.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( skeleton.GetLocalRotation( 0 ).Rotate( Vec3( 0.0f, 1.0f, 0.0f ) ), expected, 1e-5f ) );
	EXPECT_TRUE( IsClose( skeleton.GetLocalScale( 0 ), Vec3( 2.0f, 3.0f, 4.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( 0 ), Vec3( 10.0f, 0.0f, 0.0f ), 1e-6f ) );
}

TEST( AnimationLibraryTests, NoClipPutsEveryBoneBackAtItsDefault )
{
	const SlidingModel model = MakeSlidingModel();

	Skeleton skeleton;
	model.animationLib.Sample( &model.animationLib.clips[0], 1.0, model.skeletonData, skeleton );
	model.animationLib.Sample( nullptr, 0.0, model.skeletonData, skeleton );
	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( 1 ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );
}

TEST( AnimationLibraryTests, ChannelsOnBonesTheSkeletonDoesntHaveAreSkipped )
{
	SlidingModel model                                     = MakeSlidingModel();
	model.animationLib.clips[0].layers[0].channels[0].bone = 5;

	Skeleton skeleton;
	model.animationLib.Sample( &model.animationLib.clips[0], 0.5, model.skeletonData, skeleton );
	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( 1 ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );
}

TEST( AnimationLibraryTests, ClipsAreFoundByName )
{
	const SlidingModel model = MakeSlidingModel();
	EXPECT_EQ( model.animationLib.FindClip( "slide" ), &model.animationLib.clips[0] );
	EXPECT_EQ( model.animationLib.FindClip( "walk" ), nullptr );
	EXPECT_FALSE( model.animationLib.IsEmpty() );
	EXPECT_TRUE( AnimationLibrary().IsEmpty() );
}
