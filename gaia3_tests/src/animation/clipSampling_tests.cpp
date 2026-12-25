#include "testHelpers.h"
#include "testSkinning.h"

#include <core/animation/clipSampling.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/skeleton.h>

namespace
{
// Note: A root at 10 along X, and a child 1 above it that the clip moves 4 along X in one second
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
	model.skeletonData.bones = { BoneData{ "Root", SkeletonData::kNoParent, ScaledTransform( Vec3( 10.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) }, BoneData{ "Child", 0, ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), Quat(), Vec3::V_One ) } };

	AnimationClip::Channel channel = MakeChannel( 1, AnimationClip::Target::Position, Vec3( 0.0f, 1.0f, 0.0f ) );
	channel.curves[0].emplace();
	channel.curves[0]->keys = { AnimationClip::Key{ 0, 0.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ AnimationClip::kTicksPerSecond, 4.0f, AnimationClip::Key::kLinear } };

	AnimationClip clip;
	clip.name = "slide";
	clip.stop = AnimationClip::kTicksPerSecond;
	clip.layers.push_back( AnimationClip::Layer{ "base", { channel } } );
	model.animationLib.clips.push_back( clip );
	return model;
}
} // namespace

TEST( ClipSamplingTests, AClipSetsTheLocalsOfTheBonesItAnimates )
{
	const SlidingModel model = MakeSlidingModel();

	const SkeletonPose pose = GetClipPose( model.animationLib.clips[0], 0.5, model.skeletonData );
	EXPECT_TRUE( IsClose( pose.bones[0].position, Vec3( 10.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( pose.bones[1].position, Vec3( 2.0f, 1.0f, 0.0f ), 1e-5f ) );

	Skeleton skeleton;
	skeleton.SetData( model.skeletonData );
	skeleton.SetPose( pose );
	EXPECT_TRUE( IsClose( TransformPoint( skeleton.GetObjectMatrix( 1 ), Vec3::V_Zero ), Vec3( 12.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( ClipSamplingTests, RotationsAreEulerAnglesTurnedInTheirChannelsOrder )
{
	SlidingModel           model    = MakeSlidingModel();
	AnimationClip::Channel rotation = MakeChannel( 0, AnimationClip::Target::Rotation, Vec3( 90.0f, 90.0f, 0.0f ) );
	rotation.rotationOrder          = EulerOrder::ZYX;
	AnimationClip::Channel scale    = MakeChannel( 0, AnimationClip::Target::Scale, Vec3( 2.0f, 3.0f, 4.0f ) );
	model.animationLib.clips[0].layers[0].channels.push_back( rotation );
	model.animationLib.clips[0].layers[0].channels.push_back( scale );

	const SkeletonPose pose     = GetClipPose( model.animationLib.clips[0], 0.0, model.skeletonData );
	const Vec3         expected = TransformPoint( GetMatrix44FromEuler( Vec3( 90.0f, 90.0f, 0.0f ), EulerOrder::ZYX ), Vec3( 0.0f, 1.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( pose.bones[0].rotation.Rotate( Vec3( 0.0f, 1.0f, 0.0f ) ), expected, 1e-5f ) );
	EXPECT_TRUE( IsClose( pose.bones[0].scale, Vec3( 2.0f, 3.0f, 4.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( pose.bones[0].position, Vec3( 10.0f, 0.0f, 0.0f ), 1e-6f ) );
}

TEST( ClipSamplingTests, AClipOnlyWritesItsOwnDofs )
{
	SlidingModel model = MakeSlidingModel();

	// Note: It never moves, and still counts
	model.animationLib.clips[0].layers[0].channels.push_back( MakeChannel( 0, AnimationClip::Target::Scale, Vec3::V_One ) );

	AnimationPose pose{ DofData( model.skeletonData ) };
	SampleClip( model.animationLib.clips[0], 0.5, pose );
	for( const DofKind kind : kDofKinds )
	{
		EXPECT_EQ( pose.Has( GetDofId( 0, kind ) ), kind == DofKind::Scale );
		EXPECT_EQ( pose.Has( GetDofId( 1, kind ) ), kind == DofKind::Position );
	}

	// Note: What was there before stays, except for those
	const ScaledTransform before( Vec3( 5.0f, 5.0f, 5.0f ), Quat(), Vec3( 7.0f, 7.0f, 7.0f ) );
	AnimationPose         over{ DofData( model.skeletonData ) };
	over.Write( GetDofId( 1, DofKind::Position ), before );
	over.Write( GetDofId( 1, DofKind::Scale ), before );
	SampleClip( model.animationLib.clips[0], 0.5, over );
	EXPECT_TRUE( IsClose( over.GetValues( 1 ).position, Vec3( 2.0f, 1.0f, 0.0f ), 1e-5f ) );
	EXPECT_EQ( over.GetValues( 1 ).scale, before.scale );
	EXPECT_FALSE( over.Has( GetDofId( 1, DofKind::Rotation ) ) );
}

TEST( ClipSamplingTests, ChannelsOnBonesTheSkeletonDoesntHaveAreSkipped )
{
	SlidingModel model                                     = MakeSlidingModel();
	model.animationLib.clips[0].layers[0].channels[0].bone = 5;

	const SkeletonPose pose = GetClipPose( model.animationLib.clips[0], 0.5, model.skeletonData );
	EXPECT_TRUE( IsClose( pose.bones[1].position, Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );
}
