#include "testHelpers.h"
#include "testHumanoid.h"
#include "testSkinning.h"

#include <core/animation/crossfade.h>
#include <core/math/mathHelpers.h>
#include <core/model/formats/fbxFile.h>

namespace
{
// Note: One bone that rests at 9 along X. "hold" keeps it at 1, "far" at 5, and "slide" moves it from 0 to 4 in four seconds
struct OneBone
{
	OneBone()
	{
		skeletonData.bones = { BoneData{ "Bone", SkeletonData::kNoParent, ScaledTransform( Vec3( 9.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) } };
		library.clips      = { MakeClip( "hold", 1.0f, 1.0f ), MakeClip( "far", 5.0f, 5.0f ), MakeClip( "slide", 0.0f, 4.0f ) };
	}

	static AnimationClip MakeClip( const char* name, float from, float to )
	{
		const i64              stop = 4 * AnimationClip::kTicksPerSecond;
		AnimationClip::Channel channel;
		channel.bone   = 0;
		channel.target = AnimationClip::Target::Position;
		channel.curves[0].emplace();
		channel.curves[0]->keys = { AnimationClip::Key{ 0, from, AnimationClip::Key::kLinear }, AnimationClip::Key{ stop, to, AnimationClip::Key::kLinear } };

		AnimationClip clip;
		clip.name = name;
		clip.stop = stop;
		clip.layers.push_back( AnimationClip::Layer{ "base", { channel } } );
		return clip;
	}

	float GetPlace( const Crossfade& fade ) const
	{
		const SkeletonPose pose = GetPlayerPose( fade, library, skeletonData );
		return pose.bones[0].position.x;
	}

	SkeletonData     skeletonData;
	AnimationLibrary library;
};

float GetTotalShare( const Crossfade& fade )
{
	float total = 0.0f;
	for( u32 i = 0; i < fade.GetClipCount(); ++i )
	{
		total += fade.GetClipShare( i );
	}
	return total;
}
} // namespace

TEST( CrossfadeTests, WithoutClipsItRests )
{
	const OneBone bone;
	Crossfade     fade;
	fade.SetLoop( false );
	fade.SetSpeed( 2.0f );
	fade.SetTime( 1.0, bone.library );
	fade.Advance( 0.1f, bone.library );
	EXPECT_EQ( fade.GetClipCount(), 0u );
	EXPECT_EQ( fade.GetClip(), "" );
	EXPECT_EQ( fade.GetTime(), 0.0 );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 9.0f );
}

TEST( CrossfadeTests, TheFirstClipShowsAtOnce )
{
	const OneBone bone;
	Crossfade     fade;
	fade.Play( "hold", 1.0f );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 1.0f );
}

TEST( CrossfadeTests, ItGoesFromOneClipToTheOtherAndDropsTheFirst )
{
	const OneBone bone;
	Crossfade     fade;
	fade.Play( "hold", 0.0f );
	fade.Play( "far", 1.0f );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 1.0f );
	EXPECT_EQ( fade.GetClip(), "far" );

	fade.Advance( 0.25f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 1.0f + 4.0f * SmoothStep( 0.25f ) );
	fade.Advance( 0.25f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 3.0f );
	EXPECT_EQ( fade.GetClipCount(), 2u );
	EXPECT_FLOAT_EQ( fade.GetClipShare( 0 ), 0.5f );
	EXPECT_FLOAT_EQ( fade.GetClipShare( 1 ), 0.5f );

	fade.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 5.0f );
	EXPECT_EQ( fade.GetClipCount(), 1u );
	EXPECT_FLOAT_EQ( fade.GetClipShare( 0 ), 1.0f );
}

TEST( CrossfadeTests, WithoutSecondsItJumps )
{
	const OneBone bone;
	Crossfade     fade;
	fade.Play( "hold", 0.0f );
	fade.Play( "far", 1.0f );
	fade.Advance( 0.5f, bone.library );
	for( const float seconds : { 0.0f, -1.0f } )
	{
		fade.Play( "slide", seconds );
		EXPECT_EQ( fade.GetClipCount(), 1u );
		EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 0.0f );
	}
}

TEST( CrossfadeTests, AnEmptyNameFadesToTheRestPose )
{
	const OneBone bone;
	Crossfade     fade;
	fade.Play( "hold", 0.0f );
	fade.Play( "", 1.0f );
	fade.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 5.0f );
	fade.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 9.0f );
}

TEST( CrossfadeTests, TheSameClipStartsAgainFromWhereItWas )
{
	const OneBone bone;
	Crossfade     fade;
	fade.Play( "slide", 0.0f );
	fade.Advance( 2.0f, bone.library );
	fade.Play( "slide", 1.0f );
	EXPECT_EQ( fade.GetTime(), 0.0 );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 2.0f );

	// Note: Half way between the old one at 2.5 and the new one at 0.5
	fade.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 1.5f );
}

TEST( CrossfadeTests, SettingTheTimeEndsTheFade )
{
	const OneBone bone;
	Crossfade     fade;
	fade.Play( "far", 0.0f );
	fade.Play( "slide", 1.0f );
	fade.Advance( 0.1f, bone.library );
	fade.SetTime( 3.0, bone.library );
	EXPECT_EQ( fade.GetClipCount(), 1u );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 3.0f );
}

TEST( CrossfadeTests, SpeedAndLoopOnlyChangeTheNewest )
{
	const OneBone bone;
	Crossfade     fade;
	fade.Play( "slide", 0.0f );
	fade.Play( "slide", 1.0f );

	// Note: The fade takes the same time at any speed
	fade.SetSpeed( 4.0f );
	fade.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), ( 0.5f + 2.0f ) * 0.5f );
	EXPECT_DOUBLE_EQ( fade.GetTime(), 2.0 );

	// Note: Without a loop the newest stays at its end, and the old one goes around
	fade.Play( "slide", 0.0f );
	fade.SetTime( 3.75, bone.library );
	fade.Play( "slide", 1.0f );
	fade.SetLoop( false );
	fade.SetSpeed( 100.0f );
	fade.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), ( 0.25f + 4.0f ) * 0.5f );
}

TEST( CrossfadeTests, ChangingInTheMiddleOfAFadeDoesNotJump )
{
	const OneBone bone;
	Crossfade     fade;
	fade.Play( "hold", 0.0f );
	fade.Play( "far", 1.0f );
	fade.Advance( 0.5f, bone.library );
	fade.Play( "", 1.0f );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 3.0f );
	EXPECT_EQ( fade.GetClipCount(), 3u );

	// Note: "far" is whole after half a second more, so "hold" is dropped before the last fade ends
	fade.Advance( 0.5f, bone.library );
	EXPECT_EQ( fade.GetClipCount(), 2u );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 7.0f );
	EXPECT_FLOAT_EQ( GetTotalShare( fade ), 1.0f );
}

TEST( CrossfadeTests, ChangingAllTheTimeKeepsAFewClips )
{
	const OneBone bone;
	Crossfade     fade;
	for( int i = 0; i < 1000; ++i )
	{
		fade.Play( i % 2 == 0 ? "hold" : "far", 0.25f );
		fade.Advance( 1.0f / 64.0f, bone.library );
		ASSERT_LE( fade.GetClipCount(), 17u );
		ASSERT_NEAR( GetTotalShare( fade ), 1.0f, 1e-5f );
	}

	// Note: The ones that were never seen aren't kept, as while the game is paused
	const float place = bone.GetPlace( fade );
	const u32   count = fade.GetClipCount();
	for( int i = 0; i < 1000; ++i )
	{
		fade.Play( "slide", 0.25f );
	}
	EXPECT_EQ( fade.GetClipCount(), count + 1 );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), place );
}

TEST( CrossfadeTests, WithoutADofItGoesTowardWhatThePoseHas )
{
	// Note: Like a layer over a base that wrote the bone at 20, away from its rest pose
	const OneBone bone;
	AnimationPose base{ DofData( bone.skeletonData ) };
	base.Write( GetDofId( 0, DofKind::Position ), ScaledTransform( Vec3( 20.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) );
	const auto getPlaceFn = [&]( const Crossfade& fade ) {
		AnimationPose pose = base;
		fade.WritePose( bone.library, pose );
		return pose.GetSkeletonPose().bones[0].position.x;
	};
	const auto hasPlaceFn = [&]( const Crossfade& fade ) {
		AnimationPose pose = base.GetEmptyOver();
		fade.WritePose( bone.library, pose );
		return pose.Has( GetDofId( 0, DofKind::Position ) );
	};

	Crossfade fade;
	EXPECT_FALSE( hasPlaceFn( fade ) );
	fade.Play( "far", 0.0f );
	EXPECT_FLOAT_EQ( getPlaceFn( fade ), 5.0f );
	fade.Play( "", 1.0f );
	fade.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( getPlaceFn( fade ), 12.5f );

	// Note: Coming back in the middle of that fade doesn't jump, and it ends exactly at each one
	fade.Play( "far", 1.0f );
	EXPECT_FLOAT_EQ( getPlaceFn( fade ), 12.5f );
	fade.Advance( 1.0f, bone.library );
	EXPECT_FLOAT_EQ( getPlaceFn( fade ), 5.0f );
	fade.Play( "", 1.0f );
	fade.Advance( 0.999f, bone.library );
	EXPECT_TRUE( hasPlaceFn( fade ) );
	EXPECT_NEAR( getPlaceFn( fade ), 20.0f, 1e-3f );
	fade.Advance( 0.001f, bone.library );
	EXPECT_FALSE( hasPlaceFn( fade ) );
	EXPECT_EQ( getPlaceFn( fade ), 20.0f );
}

TEST( CrossfadeTests, AClipOnlyWritesTheDofsInItsMask )
{
	// Note: Two bones at rest at 9, and clips that move and scale both
	AnimationLibrary library;
	SkeletonData     skeletonData;
	for( const float value : { 1.0f, 5.0f } )
	{
		AnimationClip                        clip     = OneBone::MakeClip( value == 1.0f ? "hold" : "far", value, value );
		std::vector<AnimationClip::Channel>& channels = clip.layers[0].channels;
		channels.push_back( channels[0] );
		channels.back().target = AnimationClip::Target::Scale;
		channels.push_back( channels[0] );
		channels.back().bone = 1;
		library.clips.push_back( clip );
	}
	const ScaledTransform rest( Vec3( 9.0f, 0.0f, 0.0f ), Quat(), Vec3( 9.0f, 9.0f, 9.0f ) );
	skeletonData.bones = { BoneData{ "First", SkeletonData::kNoParent, rest }, BoneData{ "Second", 0, rest } };

	const DofId place     = GetDofId( 0, DofKind::Position );
	const DofId scale     = GetDofId( 0, DofKind::Scale );
	const DofId other     = GetDofId( 1, DofKind::Position );
	const auto  getPoseFn = [&]( const Crossfade& fade ) {
		AnimationPose pose{ DofData( skeletonData ) };
		fade.WritePose( library, pose );
		return pose;
	};
	const auto getWrittenFn = [&]( const Crossfade& fade ) {
		const DofSet written = getPoseFn( fade ).GetWritten();
		return std::vector<DofId>( written.begin(), written.end() );
	};
	using Ids = std::vector<DofId>;

	// Note: Without a mask it writes everything, and with an empty one nothing
	Crossfade fade;
	fade.SetMask( DofSet() );
	fade.Play( "hold", 0.0f );
	EXPECT_EQ( getWrittenFn( fade ), Ids( { place, scale, other } ) );
	fade.SetMask( DofSet() );
	EXPECT_EQ( getWrittenFn( fade ), Ids() );
	EXPECT_EQ( getPoseFn( fade ).GetValues( 0 ).position.x, 9.0f );

	// Note: Only one kind of dof, and one in the mask that the clip doesn't have isn't written
	DofSet places;
	places.Add( place );
	places.Add( other );
	places.Add( GetDofId( 1, DofKind::Rotation ) );
	fade.SetMask( places );
	EXPECT_EQ( getWrittenFn( fade ), Ids( { place, other } ) );
	EXPECT_EQ( getPoseFn( fade ).GetValues( 0 ).scale.x, 9.0f );

	// Note: To another clip with another mask. Each one keeps its own, and what only one writes goes to or comes from what is below
	DofSet first;
	first.AddBone( 0 );
	fade.Play( "far", 1.0f );
	fade.SetMask( first );
	fade.Advance( 0.5f, library );
	EXPECT_EQ( getWrittenFn( fade ), Ids( { place, scale, other } ) );
	EXPECT_FLOAT_EQ( getPoseFn( fade ).GetValues( 0 ).position.x, 3.0f );
	EXPECT_FLOAT_EQ( getPoseFn( fade ).GetValues( 0 ).scale.x, 7.0f );
	EXPECT_FLOAT_EQ( getPoseFn( fade ).GetValues( 1 ).position.x, 5.0f );
	fade.Advance( 0.5f, library );
	EXPECT_EQ( getWrittenFn( fade ), Ids( { place, scale } ) );
	EXPECT_EQ( getPoseFn( fade ).GetValues( 1 ).position.x, 9.0f );

	// Note: A blend space has one too
	fade.Play( BlendSpace{ { { "hold", 0.0f, 1.0f, false }, { "far", 1.0f, 1.0f, false } }, 0.0f }, 0.5f, 0.0f );
	fade.SetMask( places );
	EXPECT_EQ( getWrittenFn( fade ), Ids( { place, other } ) );
	EXPECT_FLOAT_EQ( getPoseFn( fade ).GetValues( 1 ).position.x, 3.0f );
}

TEST( CrossfadeTests, WavingWithOneArmLeavesTheRestOfTheRunAsItIs )
{
	ModelSource source;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "models/humanoid.fbx", source ) );

	const u32 arm    = source.skeleton.FindBone( "UpperArm.R" );
	const u32 armEnd = source.skeleton.bones[arm].end;
	ASSERT_EQ( armEnd, arm + 3 );
	DofSet mask;
	for( u32 bone = arm; bone < armEnd; ++bone )
	{
		mask.Add( GetDofId( bone, DofKind::Rotation ) );
	}

	Crossfade run;
	run.Play( "run", 0.0f );
	Crossfade wave;
	wave.Play( "wave", 0.0f );
	Crossfade maskedWave;
	maskedWave.Play( "wave", 0.0f );
	maskedWave.SetMask( mask );
	for( Crossfade* fade : { &run, &wave, &maskedWave } )
	{
		fade->Advance( 0.3f, source.animationLib );
	}

	const SkeletonPose running = GetPlayerPose( run, source.animationLib, source.skeleton );
	const SkeletonPose waving  = GetPlayerPose( wave, source.animationLib, source.skeleton );
	AnimationPose      pose{ DofData( source.skeleton ) };
	run.WritePose( source.animationLib, pose );
	maskedWave.WritePose( source.animationLib, pose );
	const SkeletonPose both = pose.GetSkeletonPose();
	for( u32 i = 0; i < source.skeleton.GetBoneCount(); ++i )
	{
		const SkeletonPose& expected = i >= arm && i < armEnd ? waving : running;
		EXPECT_EQ( both.bones[i].rotation, expected.bones[i].rotation ) << source.skeleton.bones[i].name;
		EXPECT_EQ( both.bones[i].position, running.bones[i].position ) << source.skeleton.bones[i].name;
	}
}

TEST( CrossfadeTests, ABlendSpaceFadesLikeAClip )
{
	const OneBone    bone;
	const BlendSpace space{ { { "hold", 0.0f, 1.0f, false }, { "far", 1.0f, 1.0f, false } }, 0.0f };
	Crossfade        fade;
	fade.SetBlendValue( 1.0f );
	EXPECT_EQ( fade.GetBlendPlayer(), nullptr );

	// Note: It starts at its value, and follows a new one
	fade.Play( space, 0.5f, 0.0f );
	ASSERT_NE( fade.GetBlendPlayer(), nullptr );
	EXPECT_EQ( fade.GetClip(), "" );
	EXPECT_EQ( fade.GetTime(), 0.0 );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 3.0f );
	fade.SetBlendValue( 1.0f );
	fade.Advance( 0.1f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 5.0f );

	// Note: To a clip, and back to the space
	fade.Play( "hold", 1.0f );
	EXPECT_EQ( fade.GetBlendPlayer(), nullptr );
	fade.SetBlendValue( 0.0f );
	fade.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 3.0f );
	fade.Advance( 0.5f, bone.library );
	EXPECT_EQ( fade.GetClipCount(), 1u );
	fade.Play( space, 1.0f, 1.0f );
	fade.Advance( 0.5f, bone.library );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 3.0f );

	// Note: There is no time to set, so it only ends the fade
	fade.SetTime( 2.0, bone.library );
	EXPECT_EQ( fade.GetClipCount(), 1u );
	EXPECT_NE( fade.GetBlendPlayer(), nullptr );
	EXPECT_FLOAT_EQ( bone.GetPlace( fade ), 5.0f );
}

TEST( CrossfadeTests, ABlendSpaceAfterAnotherGoesOnWithItsStep )
{
	const OneBone    bone;
	const BlendSpace space{ { { "far", 1.0f } } };
	Crossfade        fade;
	fade.Play( space, 1.0f, 0.0f );
	fade.Advance( 0.25f, bone.library );
	const float phase = fade.GetBlendPlayer()->GetPhase();
	EXPECT_GT( phase, 0.0f );
	fade.Play( space, 1.0f, 0.3f );
	EXPECT_EQ( fade.GetBlendPlayer()->GetPhase(), phase );

	// Note: After a clip there is no step to go on with
	fade.Play( "hold", 0.0f );
	fade.Play( space, 1.0f, 0.3f );
	EXPECT_EQ( fade.GetBlendPlayer()->GetPhase(), 0.0f );
}

// Note: Compared with what the clips do by themselves
TEST( CrossfadeTests, TheHumanoidChangesClipsAsSmoothlyAsItMoves )
{
	constexpr float kFrame  = 1.0f / 60.0f;
	constexpr float kFade   = 0.3f;
	constexpr int   kStarts = 8;

	ModelSource source;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "models/humanoid.fbx", source ) );

	// Note: Plays the first clip from some moment, and changes to the others half a fade apart. Gives the largest change of speed in m/s
	const auto getRoughestFn = [&]( const std::vector<const char*>& clips, float start ) {
		Crossfade fade;
		fade.Play( clips[0], 0.0f );
		fade.Advance( start, source.animationLib );

		TestRoughness roughness( source.skeleton );
		size_t        next = 1;
		for( int frame = 0; frame < 60; ++frame )
		{
			if( next < clips.size() && frame == 5 + static_cast<int>( next - 1 ) * 9 )
			{
				fade.Play( clips[next++], kFade );
			}
			fade.Advance( kFrame, source.animationLib );
			const SkeletonPose pose = GetPlayerPose( fade, source.animationLib, source.skeleton );
			roughness.AddPose( pose, kFrame );
		}
		return roughness.GetLargest();
	};

	const float                                 allowed = Max( getRoughestFn( { "walk" }, 0.0f ), getRoughestFn( { "run" }, 0.0f ) ) * 1.25f;
	const std::vector<std::vector<const char*>> changes = { { "walk", "idle" }, { "idle", "walk" }, { "walk", "run" }, { "walk", "run", "idle" }, { "walk", "idle", "walk" }, { "idle", "wave", "walk" }, { "run", "idle", "wave", "walk" } };
	for( const std::vector<const char*>& clips : changes )
	{
		for( int i = 0; i < kStarts; ++i )
		{
			const float start = static_cast<float>( i ) / static_cast<float>( kStarts );
			EXPECT_LT( getRoughestFn( clips, start ), allowed ) << clips[0] << " to " << clips[1] << ", " << clips.size() << " clips from " << start;
		}
	}
}
