#include "testHelpers.h"

#include <gfx/model/animation.h>
#include <math/mathHelpers.h>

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

bool IsCloseMatrix( const Matrix44& a, const Matrix44& b, float epsilon )
{
	for( int column = 0; column < 4; ++column )
	{
		if( !IsClose( a.col[column], b.col[column], epsilon ) )
			return false;
	}
	return true;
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

TEST( AnimationTests, TransformPartsFollowTheFbxFormula )
{
	// Note: The origin goes round the pivot to 1, -1, then up 2 to 1, 1
	TransformParts parts;
	parts.rotation      = Vec3( 0.0f, 0.0f, 90.0f );
	parts.rotationPivot = Vec3( 1.0f, 0.0f, 0.0f );
	parts.translation   = Vec3( 0.0f, 2.0f, 0.0f );
	EXPECT_TRUE( IsClose( Apply( parts.ToMatrix44(), Vec3::V_Zero ), Vec3( 1.0f, 1.0f, 0.0f ), 1e-5f ) );

	TransformParts scaled;
	scaled.scaling      = Vec3( 2.0f, 2.0f, 2.0f );
	scaled.scalingPivot = Vec3( 1.0f, 0.0f, 0.0f );
	EXPECT_TRUE( IsClose( Apply( scaled.ToMatrix44(), Vec3::V_Zero ), Vec3( -1.0f, 0.0f, 0.0f ), 1e-5f ) );

	// Note: The pre-rotation turns after the rotation
	TransformParts preRotated;
	preRotated.rotation    = Vec3( 90.0f, 0.0f, 0.0f );
	preRotated.preRotation = Vec3( 0.0f, 0.0f, 90.0f );
	EXPECT_TRUE( IsClose( Apply( preRotated.ToMatrix44(), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( -0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( AnimationTests, RotationOrdersTurnTheirFirstAxisFirst )
{
	// Note: XYZ takes Y to Z then Z to X, ZYX leaves Y then takes it to Z
	const Vec3 degrees( 90.0f, 90.0f, 0.0f );
	EXPECT_TRUE( IsClose( Apply( TransformParts::MakeEulerRotation( degrees, 0 ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Apply( TransformParts::MakeEulerRotation( degrees, 5 ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( AnimationTests, EulerAnglesComeBackInEveryRotationOrder )
{
	// Note: A quarter middle turn has many angles for the same rotation, so matrices are compared
	static constexpr int kAxesByOrder[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 2, 0 }, { 1, 0, 2 }, { 2, 0, 1 }, { 2, 1, 0 } };
	const float          turns[][3]         = { { 30.0f, -50.0f, 70.0f }, { -120.0f, 10.0f, 160.0f }, { 20.0f, 90.0f, 40.0f }, { 20.0f, -90.0f, 40.0f }, { 0.0f, 0.0f, 0.0f } };
	for( int order = 0; order < 6; ++order )
	{
		for( const auto& turn : turns )
		{
			float values[3]                = {};
			values[kAxesByOrder[order][0]] = turn[0];
			values[kAxesByOrder[order][1]] = turn[1];
			values[kAxesByOrder[order][2]] = turn[2];
			const Vec3 angles( values[0], values[1], values[2] );

			const Matrix44 rotation = TransformParts::MakeEulerRotation( angles, order );
			const Vec3     found    = TransformParts::GetEulerDegrees( rotation, order );
			EXPECT_TRUE( IsCloseMatrix( TransformParts::MakeEulerRotation( found, order ), rotation, 1e-4f ) ) << "order " << order << " turns " << turn[0] << ", " << turn[1] << ", " << turn[2];
		}
	}
}
TEST( AnimationTests, PartsSetFromATransformPlaceTheNodeThereAndKeepTheirPivots )
{
	TransformParts parts;
	parts.rotationOrder  = 3;
	parts.preRotation    = Vec3( -90.0f, 0.0f, 0.0f );
	parts.postRotation   = Vec3( 0.0f, 30.0f, 0.0f );
	parts.rotationPivot  = Vec3( 1.0f, 2.0f, 3.0f );
	parts.rotationOffset = Vec3( 0.5f, 0.0f, 0.0f );
	parts.scalingPivot   = Vec3( 0.0f, 1.0f, 0.0f );

	const Transform transform( Vec3( 4.0f, -2.0f, 7.0f ), Transform::FromMatrix44( TransformParts::MakeEulerRotation( Vec3( 10.0f, 20.0f, 30.0f ), 0 ) ).rotation, Vec3( 2.0f, 2.0f, 2.0f ) );
	parts.SetFromTransform( transform );
	EXPECT_TRUE( IsCloseMatrix( parts.ToMatrix44(), transform.ToMatrix44(), 1e-4f ) );
	EXPECT_TRUE( IsClose( parts.preRotation, Vec3( -90.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( parts.rotationPivot, Vec3( 1.0f, 2.0f, 3.0f ), 1e-6f ) );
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

SlidingModel MakeSlidingModel()
{
	SlidingModel model;
	model.skeletonData.defaultTransforms = { Transform( Vec3( 10.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ), Transform( Vec3( 0.0f, 1.0f, 0.0f ), Quat(), Vec3::V_One ) };
	model.skeletonData.parents           = { SkeletonData::kNoParent, 0 };

	model.animationLib.boneParts.resize( 2 );
	model.animationLib.boneParts[0].SetFromTransform( model.skeletonData.defaultTransforms[0] );
	model.animationLib.boneParts[1].SetFromTransform( model.skeletonData.defaultTransforms[1] );

	AnimationClip::Channel channel;
	channel.node         = 1;
	channel.property     = "Lcl Translation";
	channel.defaultValue = Vec3( 0.0f, 1.0f, 0.0f );
	channel.curves[0]    = MakeCurve( { AnimationClip::Key{ 0, 0.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ kSecond, 4.0f, AnimationClip::Key::kLinear } } );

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

TEST( AnimationLibraryTests, NoClipPutsEveryBoneBackAtItsDefault )
{
	const SlidingModel model = MakeSlidingModel();

	Skeleton skeleton;
	model.animationLib.Sample( &model.animationLib.clips[0], 1.0, model.skeletonData, skeleton );
	model.animationLib.Sample( nullptr, 0.0, model.skeletonData, skeleton );
	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( 1 ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );
}

TEST( AnimationLibraryTests, ChannelsOnBonesWithoutPartsAreSkipped )
{
	SlidingModel model = MakeSlidingModel();
	model.animationLib.boneParts.resize( 1 );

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
