#include "testHelpers.h"
#include "testSkinning.h"

#include <core/animation/clipPlayer.h>

namespace
{
constexpr double kLength = 2.0;

// Note: One bone that rests at 9 along X. Its clip slides it from 0 to 2 in two seconds, so its place is the time
struct SlidingBone
{
	SlidingBone()
	{
		skeletonData.bones = { BoneData{ "Bone", SkeletonData::kNoParent, ScaledTransform( Vec3( 9.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) } };

		const i64              stop = static_cast<i64>( kLength ) * AnimationClip::kTicksPerSecond;
		AnimationClip::Channel channel;
		channel.bone   = 0;
		channel.target = AnimationClip::Target::Position;
		channel.curves[0].emplace();
		channel.curves[0]->keys = { AnimationClip::Key{ 0, 0.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ stop, static_cast<float>( kLength ), AnimationClip::Key::kLinear } };

		AnimationClip slide;
		slide.name = "slide";
		slide.stop = stop;
		slide.layers.push_back( AnimationClip::Layer{ "base", { channel } } );
		AnimationClip empty;
		empty.name    = "empty";
		library.clips = { slide, empty };
	}

	float GetPlace( const ClipPlayer& player ) const
	{
		const SkeletonPose pose = GetPlayerPose( player, library, skeletonData );
		return pose.bones[0].position.x;
	}

	SkeletonData     skeletonData;
	AnimationLibrary library;
};
} // namespace

TEST( ClipPlayerTests, ItPlaysAtItsSpeed )
{
	const SlidingBone bone;
	ClipPlayer        player;
	player.SetClip( "slide" );
	EXPECT_FLOAT_EQ( bone.GetPlace( player ), 0.0f );

	player.Advance( 0.5f, bone.library );
	EXPECT_DOUBLE_EQ( player.GetTime(), 0.5 );
	EXPECT_FLOAT_EQ( bone.GetPlace( player ), 0.5f );

	player.SetSpeed( 2.0f );
	player.Advance( 0.25f, bone.library );
	EXPECT_DOUBLE_EQ( player.GetTime(), 1.0 );

	player.SetSpeed( 0.0f );
	player.Advance( 0.25f, bone.library );
	EXPECT_DOUBLE_EQ( player.GetTime(), 1.0 );

	// Note: Setting a clip starts it again, also when it is the same
	player.SetClip( "slide" );
	EXPECT_EQ( player.GetTime(), 0.0 );
}

TEST( ClipPlayerTests, ALoopGoesAroundAndTheOthersStopAtTheirEnds )
{
	const SlidingBone bone;
	for( const bool bLoop : { true, false } )
	{
		ClipPlayer player;
		player.SetClip( "slide" );
		player.SetLoop( bLoop );
		player.Advance( 2.5f, bone.library );
		EXPECT_DOUBLE_EQ( player.GetTime(), bLoop ? 0.5 : kLength );
		EXPECT_FLOAT_EQ( bone.GetPlace( player ), bLoop ? 0.5f : 2.0f );

		// Note: Backwards, over more than one turn
		player.SetTime( 0.5, bone.library );
		player.SetSpeed( -1.0f );
		player.Advance( 5.0f, bone.library );
		EXPECT_DOUBLE_EQ( player.GetTime(), bLoop ? 1.5 : 0.0 );
	}
}

TEST( ClipPlayerTests, WithoutAClipItRests )
{
	const SlidingBone bone;
	for( const char* name : { "", "missing" } )
	{
		ClipPlayer player;
		player.SetClip( name );
		player.Advance( 0.5f, bone.library );
		player.SetTime( 1.0, bone.library );
		EXPECT_EQ( player.GetTime(), 0.0 ) << name;
		EXPECT_FLOAT_EQ( bone.GetPlace( player ), 9.0f ) << name;
	}

	// Note: A clip without length stays at its start
	ClipPlayer player;
	player.SetClip( "empty" );
	player.Advance( 0.5f, bone.library );
	EXPECT_EQ( player.GetTime(), 0.0 );
	EXPECT_FLOAT_EQ( bone.GetPlace( player ), 9.0f );
}

TEST( ClipPlayerTests, TheLibraryCanChangeWhileItPlays )
{
	SlidingBone bone;
	ClipPlayer  player;
	player.SetClip( "slide" );
	player.Advance( 0.5f, bone.library );

	// Note: Without its clip it waits, and goes on once the clip is back
	AnimationLibrary others;
	player.Advance( 0.5f, others );
	EXPECT_DOUBLE_EQ( player.GetTime(), 0.5 );
	bone.library = SlidingBone().library;
	player.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( player ), 1.0f );
}
