#include "testHelpers.h"
#include "testHumanoid.h"

#include <core/animation/blendPlayer.h>
#include <core/animation/crossfade.h>
#include <core/math/mathHelpers.h>
#include <core/model/formats/fbxFile.h>

#include <math.h>

namespace
{
// Note: One bone that rests at 9 along X. "still" keeps it at 0 for 4 seconds. "slow" takes 2 seconds to go from 0 to 1, and "fast" 1 second to
// go from 0 to 3, so the place shows the phase
struct OneBone
{
	OneBone()
	{
		skeletonData.bones = { BoneData{ "Bone", SkeletonData::kNoParent, ScaledTransform( Vec3( 9.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) } };
		library.clips      = { MakeClip( "still", 0.0f, 4 ), MakeClip( "slow", 1.0f, 2 ), MakeClip( "fast", 3.0f, 1 ), MakeClip( "empty", 5.0f, 0 ) };
		space.points       = { { "still", 0.0f, 1.0f, false }, { "slow", 1.0f }, { "fast", 4.0f } };
	}

	static AnimationClip MakeClip( const char* name, float to, i64 seconds )
	{
		const i64              stop = seconds * AnimationClip::kTicksPerSecond;
		AnimationClip::Channel channel;
		channel.bone         = 0;
		channel.target       = AnimationClip::Target::Position;
		channel.defaultValue = Vec3( to, 0.0f, 0.0f );
		if( seconds > 0 )
		{
			channel.curves[0].emplace();
			channel.curves[0]->keys = { AnimationClip::Key{ 0, 0.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ stop, to, AnimationClip::Key::kLinear } };
		}

		AnimationClip clip;
		clip.name = name;
		clip.stop = stop;
		clip.layers.push_back( AnimationClip::Layer{ "base", { channel } } );
		return clip;
	}

	// Note: At its value from the start
	BlendPlayer MakePlayer( float value ) const
	{
		BlendPlayer player;
		player.SetSpace( space );
		player.JumpToValue( value );
		return player;
	}

	float GetPlace( const BlendPlayer& player ) const
	{
		SkeletonPose pose;
		player.GetPose( library, skeletonData, pose );
		return pose.bones[0].position.x;
	}

	SkeletonData     skeletonData;
	AnimationLibrary library;
	BlendSpace       space;
};

// Note: The clips that the humanoid moves with
BlendSpace MakeHumanoidSpace()
{
	BlendSpace space;
	space.points = { { "idle", 0.0f, 1.0f, false }, { "walk", 0.5f, 0.5f / 1.4f }, { "walk", 1.4f }, { "jog", 2.5f }, { "run", 4.0f } };
	return space;
}
} // namespace

TEST( BlendSpaceTests, AMixHasThePointsOnBothSides )
{
	const OneBone bone;
	struct Case
	{
		float value;
		u32   first;
		u32   second;
		float weight;
	};
	const Case cases[] = {
	    { -1.0f, 0, 0, 0.0f },
	    { 0.0f, 0, 0, 0.0f },
	    { 0.25f, 0, 1, 0.25f },
	    { 1.0f, 1, 1, 0.0f },
	    { 2.5f, 1, 2, 0.5f },
	    { 4.0f, 2, 2, 0.0f },
	    { 9.0f, 2, 2, 0.0f },
	};
	for( const Case& each : cases )
	{
		const BlendSpace::Mix mix = bone.space.GetMix( each.value );
		EXPECT_EQ( mix.first, each.first ) << each.value;
		EXPECT_EQ( mix.second, each.second ) << each.value;
		EXPECT_FLOAT_EQ( mix.weight, each.weight ) << each.value;
	}
}

TEST( BlendPlayerTests, EachPointGivesItsClip )
{
	const OneBone bone;

	BlendPlayer slow = bone.MakePlayer( 1.0f );
	slow.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( slow.GetPhase(), 0.25f );
	EXPECT_FLOAT_EQ( bone.GetPlace( slow ), 0.25f );

	BlendPlayer fast = bone.MakePlayer( 4.0f );
	fast.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( fast.GetPhase(), 0.5f );
	EXPECT_FLOAT_EQ( bone.GetPlace( fast ), 1.5f );
}

TEST( BlendPlayerTests, BetweenTwoPointsTheStepsCoverTheGround )
{
	// Note: One turn of "slow" is 2 m and one of "fast" 4, so half way it is 3 m, at 2.5 m/s
	const OneBone bone;
	BlendPlayer   player = bone.MakePlayer( 2.5f );
	player.Advance( 0.6f, bone.library );
	EXPECT_NEAR( player.GetPhase(), 0.5f, 1e-6f );
	EXPECT_NEAR( bone.GetPlace( player ), ( 0.5f + 1.5f ) * 0.5f, 1e-5f );

	// Note: Over the last point its clip plays faster, and below the first one slower
	BlendPlayer faster = bone.MakePlayer( 8.0f );
	faster.Advance( 0.25f, bone.library );
	EXPECT_NEAR( faster.GetPhase(), 0.5f, 1e-6f );
	BlendPlayer slower;
	slower.SetSpace( BlendSpace{ { { "slow", 1.0f } } } );
	slower.JumpToValue( 0.5f );
	slower.Advance( 1.0f, bone.library );
	EXPECT_NEAR( slower.GetPhase(), 0.25f, 1e-6f );
	slower.JumpToValue( 0.0f );
	slower.Advance( 1.0f, bone.library );
	EXPECT_NEAR( slower.GetPhase(), 0.25f, 1e-6f );
}

TEST( BlendPlayerTests, AClipCanPlayAtAnotherSpeed )
{
	OneBone bone;
	bone.space.points = { { "still", 0.0f, 1.0f, false }, { "slow", 0.5f, 0.5f }, { "slow", 1.0f } };
	for( const float value : { 0.5f, 0.75f, 1.0f } )
	{
		// Note: The steps are as long in both points, so only their pace changes
		BlendPlayer player = bone.MakePlayer( value );
		player.Advance( 1.0f, bone.library );
		EXPECT_NEAR( player.GetPhase(), value * 0.5f, 1e-6f ) << value;
		EXPECT_NEAR( bone.GetPlace( player ), value * 0.5f, 1e-5f ) << value;
	}
}

TEST( BlendPlayerTests, AClipThatIsNotInStepHasItsOwnTime )
{
	OneBone bone;
	bone.space.points[0].clip = "slow";
	bone.space.points[1].clip = "fast";
	BlendPlayer player        = bone.MakePlayer( 0.0f );
	player.Advance( 1.0f, bone.library );
	EXPECT_EQ( player.GetPhase(), 0.0f );
	EXPECT_FLOAT_EQ( bone.GetPlace( player ), 0.5f );

	// Note: Mixed with it, the steps keep the pace of their clip
	player.JumpToValue( 0.5f );
	player.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( player.GetPhase(), 0.5f );
	EXPECT_FLOAT_EQ( bone.GetPlace( player ), ( 0.75f + 1.5f ) * 0.5f );
}

TEST( BlendPlayerTests, TheValueChangesLittleByLittle )
{
	OneBone bone;
	bone.space.secondsPerPoint = 0.5f;
	BlendPlayer player         = bone.MakePlayer( 0.0f );
	player.SetValue( 3.25f );
	EXPECT_EQ( player.GetValue(), 0.0f );

	// Note: Each point takes the same time, near or far from the last one
	player.Advance( 0.25f, bone.library );
	EXPECT_FLOAT_EQ( player.GetValue(), 0.5f );
	player.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( player.GetValue(), 2.5f );
	player.Advance( 5.0f, bone.library );
	EXPECT_EQ( player.GetValue(), 3.25f );
	player.SetValue( -1.0f );
	player.Advance( 0.625f, bone.library );
	EXPECT_FLOAT_EQ( player.GetValue(), 0.5f );

	// Note: Outside the list the pose is the same, so it isn't limited there
	player.JumpToValue( 4.0f );
	player.SetValue( 9.0f );
	player.Advance( 0.01f, bone.library );
	EXPECT_EQ( player.GetValue(), 9.0f );
	player.SetValue( 1.0f );
	player.Advance( 0.25f, bone.library );
	EXPECT_FLOAT_EQ( player.GetValue(), 2.5f );

	// Note: Without a limit it changes at once
	bone.space.secondsPerPoint = 0.0f;
	player.SetSpace( bone.space );
	player.SetValue( 4.0f );
	player.Advance( 0.01f, bone.library );
	EXPECT_EQ( player.GetValue(), 4.0f );
}

TEST( BlendPlayerTests, SpacesThatMissSomethingRest )
{
	OneBone     bone;
	BlendPlayer none;
	none.SetValue( 1.0f );
	none.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( none ), 9.0f );

	// Note: Neither a clip that doesn't exist nor one without length has a pace, so the other one gives it
	for( const char* name : { "missing", "empty" } )
	{
		bone.space.points  = { { name, 1.0f }, { "fast", 2.0f } };
		const float place  = std::string( name ) == "empty" ? 5.0f : 9.0f;
		BlendPlayer player = bone.MakePlayer( 1.0f );
		player.Advance( 0.5f, bone.library );
		EXPECT_EQ( player.GetPhase(), 0.0f ) << name;
		EXPECT_FLOAT_EQ( bone.GetPlace( player ), place ) << name;
		player.JumpToValue( 1.5f );
		player.Advance( 0.5f, bone.library );
		EXPECT_FLOAT_EQ( player.GetPhase(), 0.5f ) << name;
		EXPECT_FLOAT_EQ( bone.GetPlace( player ), ( place + 1.5f ) * 0.5f ) << name;
	}

	// Note: Steps at 0 m/s don't go anywhere, so they keep the pace of their clip
	bone.space.points   = { { "fast", 0.0f } };
	BlendPlayer inPlace = bone.MakePlayer( 0.0f );
	inPlace.Advance( 0.25f, bone.library );
	EXPECT_FLOAT_EQ( inPlace.GetPhase(), 0.25f );
}

TEST( BlendPlayerTests, PointsOutOfOrderAssert )
{
	BlendPlayer player;
	{
		ExpectAsserts expected( 1 );
		player.SetSpace( BlendSpace{ { { "a", 1.0f }, { "b", 0.0f } } } );
	}
	{
		ExpectAsserts expected( 1 );
		player.SetSpace( BlendSpace{ { { "a", 1.0f }, { "b", 1.0f } } } );
	}
}

TEST( BlendPlayerTests, TheHumanoidsFeetGoAtTheSpeedOfTheGround )
{
	constexpr float kFrame = 1.0f / 120.0f;

	ModelSource source;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "models/humanoid.fbx", source ) );

	// Note: When the foot leaves the ground in each clip, as part of it
	const float leaves[] = { 0.6f, 0.6f, 0.6f, 0.42f, 0.3f };
	for( const float speed : { 0.2f, 0.35f, 0.5f, 0.7f, 1.05f, 1.4f, 1.7f, 2.0f, 2.5f, 3.2f, 4.0f, 5.0f } )
	{
		BlendPlayer player;
		player.SetSpace( MakeHumanoidSpace() );
		player.JumpToValue( speed );
		const BlendSpace::Mix mix       = player.GetSpace().GetMix( speed );
		const float           lastPhase = leaves[mix.first] + ( leaves[mix.second] - leaves[mix.first] ) * mix.weight;

		const auto getFootFn = [&]() {
			SkeletonPose pose;
			player.GetPose( source.animationLib, source.skeleton, pose );
			return GetFootPoints( source, pose, ".L" );
		};
		float             moved  = 0.0f;
		float             time   = 0.0f;
		std::vector<Vec3> before = getFootFn();
		while( true )
		{
			player.Advance( kFrame, source.animationLib );
			if( player.GetPhase() > lastPhase * 0.95f )
				break;

			const std::vector<Vec3> after  = getFootFn();
			const u64               lowest = GetLowest( before );
			moved += after[lowest].z - before[lowest].z;
			time += kFrame;
			EXPECT_GT( before[lowest].y, speed < 0.5f ? -0.03f : -0.02f ) << speed;
			before = after;
		}
		EXPECT_NEAR( moved / time, speed, speed * 0.05f ) << speed;
	}
}

TEST( BlendPlayerTests, TheHumanoidStartsAndStopsAsSmoothlyAsItRuns )
{
	constexpr float kFrame  = 1.0f / 60.0f;
	constexpr int   kStarts = 8;

	ModelSource source;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "models/humanoid.fbx", source ) );

	// Note: Goes from one speed to the other from some moment, and back
	const auto getRoughestFn = [&]( float from, float to, float start ) {
		BlendPlayer player;
		player.SetSpace( MakeHumanoidSpace() );
		player.JumpToValue( 1.4f );
		player.Advance( start, source.animationLib );
		player.JumpToValue( from );

		TestRoughness roughness( source.skeleton );
		for( int frame = 0; frame < 150; ++frame )
		{
			player.SetValue( frame > 5 && frame < 75 ? to : from );
			player.Advance( kFrame, source.animationLib );
			SkeletonPose pose;
			player.GetPose( source.animationLib, source.skeleton, pose );
			roughness.AddPose( pose, kFrame );
		}
		return roughness.GetLargest();
	};

	const float allowed = getRoughestFn( 4.0f, 4.0f, 0.0f ) * 1.25f;
	for( int i = 0; i < kStarts; ++i )
	{
		const float start = static_cast<float>( i ) / static_cast<float>( kStarts );
		EXPECT_LT( getRoughestFn( 0.0f, 4.0f, start ), allowed ) << start;
		EXPECT_LT( getRoughestFn( 0.0f, 1.4f, start ), allowed ) << start;
		EXPECT_LT( getRoughestFn( 1.4f, 2.5f, start ), allowed ) << start;
	}
}

TEST( BlendPlayerTests, TheHumanoidWavesAndMovesAgainAsSmoothlyAsItRuns )
{
	constexpr float kFrame  = 1.0f / 60.0f;
	constexpr float kFade   = 0.3f;
	constexpr int   kStarts = 8;

	ModelSource source;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "models/humanoid.fbx", source ) );

	const auto getRoughestFn = [&]( float speed, float start, bool bWaves ) {
		Crossfade fade;
		fade.Play( MakeHumanoidSpace(), speed, 0.0f );
		fade.Advance( start, source.animationLib );

		TestRoughness roughness( source.skeleton );
		for( int frame = 0; frame < 90; ++frame )
		{
			if( bWaves && frame == 5 )
			{
				fade.Play( "wave", kFade );
			}
			if( bWaves && frame == 45 )
			{
				fade.Play( MakeHumanoidSpace(), speed, kFade );
			}
			fade.Advance( kFrame, source.animationLib );
			SkeletonPose pose;
			fade.GetPose( source.animationLib, source.skeleton, pose );
			roughness.AddPose( pose, kFrame );
		}
		return roughness.GetLargest();
	};

	const float allowed = getRoughestFn( 4.0f, 0.0f, false ) * 1.25f;
	for( const float speed : { 0.0f, 1.4f, 2.0f, 4.0f } )
	{
		for( int i = 0; i < kStarts; ++i )
		{
			const float start = static_cast<float>( i ) / static_cast<float>( kStarts );
			EXPECT_LT( getRoughestFn( speed, start, true ), allowed ) << speed << " m/s from " << start;
		}
	}
}
