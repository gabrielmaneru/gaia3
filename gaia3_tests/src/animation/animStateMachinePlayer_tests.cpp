#include "testHelpers.h"
#include "testHumanoid.h"
#include "testSkinning.h"

#include <core/animation/animStateMachinePlayer.h>
#include <core/math/mathHelpers.h>

#include <gtest/gtest.h>

#include <math.h>
#include <optional>
#include <string>

namespace
{
constexpr float kFrame  = 1.0f / 60.0f;
constexpr float kGround = 0.012f;

SkeletonPose GetStatesPose( const AnimStateMachinePlayer& player, const SkeletonData& data )
{
	const DofData dofData( data );
	AnimPose      pose( dofData );
	player.WritePose( pose );
	return pose.GetSkeletonPose();
}

// Note: One bone. "one", "two" and "three" keep it at 1, 2 and 3 along X for a second, and "short" at 4 for 0.1 seconds. "one" and "three" move
// at 1 and 3 m/s, and have marks called "step"
struct Machine
{
	explicit Machine( const std::string& transitions, const std::string& blendExtra = "" )
	{
		const ScaledTransform rest( Vec3( 9.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One );
		skeletonData.bones = { BoneData{ "Bone", SkeletonData::kNoParent, rest } };
		library.clips      = { MakeClip( "one", 1.0f, 1.0 ), MakeClip( "two", 2.0f, 1.0 ), MakeClip( "three", 3.0f, 1.0 ), MakeClip( "short", 4.0f, 0.1 ) };
		SetSteps( library.clips[0], 1.0f, { 0.25, 0.75 } );
		SetSteps( library.clips[2], 3.0f, { 0.5 } );

		const std::string text = R"({ "parameters": { "speed": 0.0, "bOn": false }, "triggers": [ "go", "other" ], "start": "a", "states": {
			"a": { "clip": "one" }, "b": { "clip": "two", "bLoop": false }, "c": { "clip": "three", "bLoop": false },
			"short": { "clip": "short", "bLoop": false }, "gone": { "clip": "missing", "bLoop": false },
			"move": { "blend": "speed", "clips": { "one": 1.0, "three": 3.0 } )"
		                         + blendExtra + R"( },
			"other": { "blend": "speed", "clips": { "one": 1.0 } }, "speedy": { "blend": "speed", "clips": [ "three", "two", "one" ], "startAt": "step" } },
			"transitions": [)" + transitions
		                         + "] }";
		EXPECT_TRUE( AnimStateMachine::ReadText( text, data ) );
		player.Start( data, library );
	}

	static void SetSteps( AnimationClip& clip, float groundSpeed, const std::vector<double>& seconds )
	{
		clip.groundSpeed = groundSpeed;
		clip.marks.clear();
		for( const double second : seconds )
		{
			clip.marks.push_back( { "step", clip.GetTime( second ) } );
		}
	}

	static AnimationClip MakeClip( const char* name, float place, double seconds )
	{
		AnimationClip::Channel channel;
		channel.bone   = 0;
		channel.target = AnimationClip::Target::Position;
		channel.curves[0].emplace();
		channel.curves[0]->keys = { AnimationClip::Key{ 0, place, AnimationClip::Key::kLinear } };

		AnimationClip clip;
		clip.name = name;
		clip.stop = static_cast<i64>( seconds * static_cast<double>( AnimationClip::kTicksPerSecond ) );
		clip.layers.push_back( AnimationClip::Layer{ "base", { channel } } );
		return clip;
	}

	void Advance( float seconds ) { player.Advance( seconds ); }

	std::string GetState() const { return player.GetState()->name; }
	float       GetPlace() const { return GetStatesPose( player, skeletonData ).bones[0].position.x; }

	SkeletonData           skeletonData;
	AnimationLibrary       library;
	AnimStateMachineData   data;
	AnimStateMachinePlayer player;
};
} // namespace

TEST( AnimStateMachinePlayerTests, WithoutAStateMachineItDoesNothing )
{
	AnimStateMachinePlayer player;
	EXPECT_EQ( player.GetState(), nullptr );
	EXPECT_FALSE( player.SetParameter( "speed", 1.0f ) );
	EXPECT_FALSE( player.SetTrigger( "go" ) );
	player.Advance( 0.1f );
	EXPECT_EQ( player.GetCrossfade().GetClipCount(), 0u );
}

TEST( AnimStateMachinePlayerTests, ItStartsInTheFirstStateAtOnce )
{
	Machine machine( R"({ "from": "a", "to": "b", "trigger": "go" })" );
	EXPECT_EQ( machine.GetState(), "a" );
	EXPECT_EQ( machine.GetPlace(), 1.0f );
	machine.Advance( 5.0f );
	EXPECT_EQ( machine.GetState(), "a" );

	// Note: Starting again forgets everything
	EXPECT_TRUE( machine.player.SetParameter( "speed", 2.0f ) );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "b" );
	machine.player.SetTrigger( "go" );
	machine.player.Start( machine.data, machine.library );
	EXPECT_EQ( machine.GetState(), "a" );
	EXPECT_EQ( machine.GetPlace(), 1.0f );
	EXPECT_EQ( machine.player.GetParameterValue( machine.data.FindParameter( "speed" ) ), 0.0f );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "a" );
}

TEST( AnimStateMachinePlayerTests, OnlyWhatItHasCanBeSet )
{
	Machine machine( "" );
	EXPECT_TRUE( machine.player.SetParameter( "speed", 2.0f ) );
	EXPECT_TRUE( machine.player.SetParameter( "bOn", true ) );
	EXPECT_TRUE( machine.player.SetTrigger( "go" ) );
	EXPECT_EQ( machine.player.GetParameterValue( machine.data.FindParameter( "speed" ) ), 2.0f );
	EXPECT_EQ( machine.player.GetParameterValue( machine.data.FindParameter( "bOn" ) ), 1.0f );

	EXPECT_FALSE( machine.player.SetParameter( "sped", 2.0f ) );
	EXPECT_FALSE( machine.player.SetParameter( "speed", true ) );
	EXPECT_FALSE( machine.player.SetParameter( "bOn", 0.0f ) );
	EXPECT_FALSE( machine.player.SetParameter( "go", true ) );
	EXPECT_FALSE( machine.player.SetTrigger( "bOn" ) );
	EXPECT_EQ( machine.player.GetParameterValue( machine.data.FindParameter( "speed" ) ), 2.0f );
	EXPECT_EQ( machine.player.GetParameterValue( machine.data.FindParameter( "bOn" ) ), 1.0f );
}

TEST( AnimStateMachinePlayerTests, EachKindOfConditionIsAsked )
{
	Machine machine( R"({ "from": "a", "to": "b", "when": [ "bOn" ] }, { "from": "b", "to": "a", "when": [ "!bOn" ] },
		{ "from": "a", "to": "c", "when": [ "speed > 1" ] }, { "from": "c", "to": "a", "when": [ "speed < 1" ] })" );
	machine.player.SetParameter( "bOn", true );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "b" );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "b" );
	machine.player.SetParameter( "bOn", false );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "a" );

	// Note: Exactly at the number neither is true
	machine.player.SetParameter( "speed", 1.0f );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "a" );
	machine.player.SetParameter( "speed", 1.5f );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "c" );
	machine.player.SetParameter( "speed", 1.0f );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "c" );
	machine.player.SetParameter( "speed", 0.5f );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "a" );
}

TEST( AnimStateMachinePlayerTests, AllTheConditionsAndTheTriggerAreNeeded )
{
	// Note: Each bit is one of the three
	for( u32 given = 0; given < 8; ++given )
	{
		Machine machine( R"({ "from": "a", "to": "b", "trigger": "go", "when": [ "bOn", "speed > 1" ] })" );
		machine.player.SetParameter( "bOn", ( given & 1 ) != 0 );
		machine.player.SetParameter( "speed", ( given & 2 ) != 0 ? 2.0f : 0.0f );
		machine.player.SetTrigger( ( given & 4 ) != 0 ? "go" : "other" );
		machine.Advance( 0.1f );
		EXPECT_EQ( machine.GetState(), given == 7 ? "b" : "a" ) << given;
	}
}

TEST( AnimStateMachinePlayerTests, TheFirstPossibleTransitionOfTheFileWins )
{
	Machine machine( R"({ "from": "a", "to": "c", "when": [ "speed > 5" ] }, { "from": "a", "to": "b", "when": [ "bOn" ] },
		{ "from": "a", "to": "c", "when": [ "bOn" ] }, { "from": "b", "to": "c", "when": [ "bOn" ] })" );
	machine.player.SetParameter( "bOn", true );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "b" );

	// Note: One in each update
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "c" );
}

TEST( AnimStateMachinePlayerTests, FromAnyStateIsNotFromItself )
{
	Machine machine( R"({ "to": "b", "when": [ "bOn" ], "fade": 0 }, { "from": "a", "to": "c", "trigger": "go" })" );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "c" );
	machine.player.SetParameter( "bOn", true );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "b" );

	// Note: It doesn't start the clip again
	machine.Advance( 0.1f );
	machine.Advance( 0.1f );
	EXPECT_NEAR( machine.player.GetCrossfade().GetTime(), 0.3, 1e-6 );
}

TEST( AnimStateMachinePlayerTests, ATriggerLastsForOneUpdate )
{
	Machine machine( R"({ "from": "a", "to": "b", "trigger": "go", "when": [ "bOn" ] }, { "from": "b", "to": "c", "trigger": "go" })" );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "a" );

	// Note: It was lost, so it doesn't count when the condition is true later
	machine.player.SetParameter( "bOn", true );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "a" );

	// Note: Set twice it is still one, and it is used only once
	machine.player.SetTrigger( "go" );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "b" );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "b" );
}

TEST( AnimStateMachinePlayerTests, ChangingInTheMiddleOfAFadeDoesNotJump )
{
	Machine machine( R"({ "from": "a", "to": "c", "trigger": "go", "fade": 1 }, { "from": "c", "to": "a", "trigger": "go", "fade": 1 })" );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.25f );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 1.0f + 2.0f * SmoothStep( 0.25f ) );
	machine.Advance( 0.25f );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 2.0f );

	machine.player.SetTrigger( "go" );
	machine.Advance( 0.0f );
	EXPECT_EQ( machine.GetState(), "a" );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 2.0f );
	machine.Advance( 1.0f );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 1.0f );
}

TEST( AnimStateMachinePlayerTests, AtTheEndTheFadeEndsWithTheClip )
{
	Machine machine( R"({ "from": "a", "to": "b", "trigger": "go", "fade": 0 }, { "from": "b", "to": "c", "bAtEnd": true, "fade": 0.25 })" );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.0f );
	machine.Advance( 0.5f );
	machine.Advance( 0.125f );
	machine.Advance( 0.125f );
	EXPECT_EQ( machine.GetState(), "b" );
	EXPECT_EQ( machine.GetPlace(), 2.0f );
	machine.Advance( 0.125f );
	EXPECT_EQ( machine.GetState(), "c" );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 2.5f );
	machine.Advance( 0.125f );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 3.0f );
	EXPECT_EQ( machine.player.GetCrossfade().GetClipCount(), 1u );
}

TEST( AnimStateMachinePlayerTests, AfterTheEndItStillFades )
{
	Machine machine( R"({ "from": "a", "to": "b", "trigger": "go", "fade": 0 }, { "from": "b", "to": "c", "bAtEnd": true, "when": [ "bOn" ], "fade": 0.5 })" );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.0f );
	machine.Advance( 3.0f );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "b" );

	// Note: The clip is over since long ago, and its last pose fades out
	machine.player.SetParameter( "bOn", true );
	machine.Advance( 0.25f );
	EXPECT_EQ( machine.GetState(), "c" );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 2.5f );
}

TEST( AnimStateMachinePlayerTests, AShortClipIsStillSeen )
{
	Machine machine( R"({ "from": "a", "to": "short", "trigger": "go", "fade": 0 }, { "from": "short", "to": "c", "bAtEnd": true, "fade": 1 })" );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.0f );
	machine.Advance( 0.04f );
	EXPECT_EQ( machine.GetState(), "short" );
	EXPECT_EQ( machine.GetPlace(), 4.0f );
	machine.Advance( 0.02f );
	machine.Advance( 0.02f );
	EXPECT_EQ( machine.GetState(), "c" );

	// Note: The fade is half of the clip
	machine.Advance( 0.05f );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 3.0f );
}

TEST( AnimStateMachinePlayerTests, AClipThatTheModelDoesNotHaveIsOverAtOnce )
{
	Machine machine( R"({ "from": "a", "to": "gone", "trigger": "go", "fade": 0 }, { "from": "gone", "to": "c", "bAtEnd": true, "fade": 0 })" );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "gone" );
	EXPECT_EQ( machine.GetPlace(), 9.0f );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "c" );
}

TEST( AnimStateMachinePlayerTests, ABlendFollowsItsParameter )
{
	Machine machine( R"({ "from": "a", "to": "move", "when": [ "speed > 0" ], "fade": 0 })" );
	machine.player.SetParameter( "speed", 1.0f );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "move" );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 1.0f );

	// Note: As fast as the blend space allows, which is 0.2 seconds from one clip to the next
	machine.player.SetParameter( "speed", 3.0f );
	machine.Advance( 0.1f );
	EXPECT_NEAR( machine.GetPlace(), 2.0f, 1e-4f );
	machine.Advance( 0.2f );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 3.0f );
}

TEST( AnimStateMachinePlayerTests, ItWaitsForAMomentOfTheStep )
{
	// Note: At 1 m/s the step takes a second, as the clip
	Machine machine( R"({ "from": "a", "to": "move", "when": [ "bOn" ], "fade": 0 },
		{ "from": "move", "to": "b", "when": [ "!bOn" ], "at": "step", "waitAt": "one", "fade": 0 })" );
	machine.player.SetParameter( "speed", 1.0f );
	machine.player.SetParameter( "bOn", true );
	machine.Advance( 0.3f );
	machine.Advance( 0.075f );
	const BlendPlayer& blend = *machine.player.GetCrossfade().GetBlendPlayer();
	EXPECT_FLOAT_EQ( blend.GetPhase(), 0.375f );
	EXPECT_EQ( machine.player.GetWaitingTransition(), nullptr );

	// Note: The speed goes to 0, and the step still ends
	machine.player.SetParameter( "bOn", false );
	machine.player.SetParameter( "speed", 0.0f );
	machine.Advance( 0.25f );
	EXPECT_EQ( machine.GetState(), "move" );
	EXPECT_EQ( machine.player.GetWaitingTransition(), &machine.data.transitions[1] );
	EXPECT_FLOAT_EQ( blend.GetPhase(), 0.625f );

	// Note: It is forgotten when the condition isn't true anymore, though that moment comes
	machine.player.SetParameter( "bOn", true );
	machine.player.SetParameter( "speed", 1.0f );
	machine.Advance( 0.25f );
	machine.Advance( 0.25f );
	EXPECT_EQ( machine.GetState(), "move" );
	EXPECT_EQ( machine.player.GetWaitingTransition(), nullptr );

	// Note: The next one is in the next step, at 0.25
	machine.player.SetParameter( "bOn", false );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "move" );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "move" );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "b" );
	EXPECT_EQ( machine.player.GetLastTransition(), &machine.data.transitions[1] );
	EXPECT_EQ( machine.player.GetWaitingTransition(), nullptr );
}

TEST( AnimStateMachinePlayerTests, AnotherTransitionCanBeTakenWhileItWaits )
{
	Machine machine( R"({ "from": "a", "to": "move", "when": [ "bOn" ], "fade": 0 },
		{ "from": "move", "to": "b", "when": [ "!bOn" ], "at": "step", "fade": 0 }, { "from": "move", "to": "c", "trigger": "go" })" );
	machine.player.SetParameter( "speed", 1.0f );
	machine.player.SetParameter( "bOn", true );
	machine.Advance( 0.1f );
	machine.player.SetParameter( "bOn", false );
	machine.Advance( 0.1f );
	EXPECT_NE( machine.player.GetWaitingTransition(), nullptr );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "c" );
	EXPECT_EQ( machine.player.GetWaitingTransition(), nullptr );
}

TEST( AnimStateMachinePlayerTests, ABlendStartsAtItsMark )
{
	Machine machine( R"({ "from": "a", "to": "move", "trigger": "go", "fade": 0 }, { "from": "move", "to": "other", "trigger": "other" })", R"(, "startAt": "step")" );
	machine.player.SetParameter( "speed", 1.0f );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.0f );
	EXPECT_FLOAT_EQ( machine.player.GetCrossfade().GetBlendPlayer()->GetPhase(), 0.25f );
	machine.Advance( 0.5f );
	EXPECT_FLOAT_EQ( machine.player.GetCrossfade().GetBlendPlayer()->GetPhase(), 0.75f );

	// Note: From one blend space to another it goes on with the step
	machine.player.SetTrigger( "other" );
	machine.Advance( 0.0f );
	EXPECT_EQ( machine.GetState(), "other" );
	EXPECT_FLOAT_EQ( machine.player.GetCrossfade().GetBlendPlayer()->GetPhase(), 0.75f );
}

TEST( AnimStateMachinePlayerTests, TheMiddleOfTheFadeFallsOnTheMark )
{
	Machine machine( R"({ "from": "a", "to": "move", "trigger": "go", "fade": 0.25 }, { "from": "move", "to": "b", "when": [ "!bOn" ], "at": "step", "waitAt": "one", "fade": 0.25 })", R"(, "startAt": "step")" );
	machine.player.SetParameter( "speed", 1.0f );
	machine.player.SetParameter( "bOn", true );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.0f );
	EXPECT_FLOAT_EQ( machine.player.GetCrossfade().GetBlendPlayer()->GetPhase(), 0.125f );

	machine.Advance( 0.25f );
	machine.player.SetParameter( "bOn", false );
	machine.Advance( 0.225f );
	EXPECT_FLOAT_EQ( machine.player.GetCrossfade().GetBlendPlayer()->GetPhase(), 0.6f );
	machine.Advance( 0.05f );
	EXPECT_EQ( machine.GetState(), "move" );
	machine.Advance( 0.0f );
	EXPECT_EQ( machine.GetState(), "b" );
}

TEST( AnimStateMachinePlayerTests, WithoutTheMarkItDoesNotWait )
{
	Machine machine( R"({ "from": "a", "to": "speedy", "trigger": "go", "fade": 0 }, { "from": "speedy", "to": "b", "when": [ "!bOn" ], "at": "step", "waitAt": "one" })" );
	machine.library.clips[0].marks = { { "sound", 0 } };
	machine.player.SetParameter( "speed", 1.0f );
	machine.player.SetParameter( "bOn", true );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.0f );
	EXPECT_EQ( machine.GetState(), "speedy" );
	EXPECT_EQ( machine.player.GetCrossfade().GetBlendPlayer()->GetPhase(), 0.0f );
	machine.player.SetParameter( "bOn", false );
	machine.player.SetParameter( "speed", 0.0f );
	machine.Advance( 0.01f );
	EXPECT_EQ( machine.GetState(), "b" );

	// Note: Neither when the clip to wait at has no speed, as then it isn't in the blend
	Machine other( R"({ "from": "a", "to": "speedy", "trigger": "go", "fade": 0 }, { "from": "speedy", "to": "b", "when": [ "!bOn" ], "at": "step", "waitAt": "one" })" );
	other.library.clips[0].groundSpeed = 0.0f;
	other.player.SetTrigger( "go" );
	other.Advance( 0.0f );
	EXPECT_EQ( other.GetState(), "speedy" );
	other.Advance( 0.01f );
	EXPECT_EQ( other.GetState(), "b" );
}

TEST( AnimStateMachinePlayerTests, ABlendBySpeedUsesTheSpeedsOfTheClips )
{
	Machine machine( R"({ "from": "a", "to": "speedy", "trigger": "go", "fade": 0 })" );
	machine.player.SetParameter( "speed", 2.0f );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.0f );

	// Note: "two" has no speed, so it is left out
	const std::vector<BlendPoint>& points = machine.player.GetCrossfade().GetBlendPlayer()->GetSpace().points;
	ASSERT_EQ( points.size(), 2u );
	EXPECT_EQ( points[0].clip, "one" );
	EXPECT_EQ( points[0].value, 1.0f );
	EXPECT_EQ( points[1].clip, "three" );
	EXPECT_EQ( points[1].value, 3.0f );
	EXPECT_FLOAT_EQ( machine.GetPlace(), 2.0f );

	// Note: Without any speed it shows the rest pose
	Machine none( R"({ "from": "a", "to": "speedy", "trigger": "go", "fade": 0 }, { "from": "speedy", "to": "b", "when": [ "bOn" ], "at": "step" })" );
	for( AnimationClip& clip : none.library.clips )
	{
		clip.groundSpeed = 0.0f;
	}
	none.player.SetTrigger( "go" );
	none.Advance( 0.1f );
	none.Advance( 0.1f );
	EXPECT_EQ( none.GetPlace(), 9.0f );
	none.player.SetParameter( "bOn", true );
	none.Advance( 0.1f );
	EXPECT_EQ( none.GetState(), "b" );
}

TEST( AnimStateMachinePlayerTests, EachDictionaryHasItsOwnMarksAndSpeeds )
{
	Machine          machine( R"({ "from": "a", "to": "speedy", "trigger": "go", "fade": 0 }, { "from": "speedy", "to": "b", "when": [ "bOn" ], "at": "step", "waitAt": "one", "fade": 0 })" );
	AnimationLibrary slow = machine.library;
	Machine::SetSteps( slow.clips[0], 0.5f, { 0.4 } );

	AnimStateMachinePlayer other;
	other.Start( machine.data, slow );
	for( AnimStateMachinePlayer* player : { &machine.player, &other } )
	{
		player->SetParameter( "speed", 0.5f );
		player->SetTrigger( "go" );
		player->Advance( 0.0f );
	}
	const BlendPlayer& blend = *machine.player.GetCrossfade().GetBlendPlayer();
	EXPECT_FLOAT_EQ( blend.GetPhase(), 0.25f );
	EXPECT_FLOAT_EQ( other.GetCrossfade().GetBlendPlayer()->GetPhase(), 0.4f );
	EXPECT_EQ( other.GetCrossfade().GetBlendPlayer()->GetSpace().points[0].value, 0.5f );

	// Note: In the same time, one makes a turn each second and the other each two
	machine.Advance( 0.5f );
	other.Advance( 0.5f );
	EXPECT_FLOAT_EQ( blend.GetPhase(), 0.5f );
	EXPECT_FLOAT_EQ( other.GetCrossfade().GetBlendPlayer()->GetPhase(), 0.9f );
}

TEST( AnimStateMachinePlayerTests, ItCanStartInABlendBySpeed )
{
	Machine              machine( "" );
	AnimStateMachineData data;
	ASSERT_TRUE( AnimStateMachine::ReadText( R"({ "parameters": { "speed": 3 }, "start": "move", "states": { "move": { "blend": "speed", "clips": [ "one", "three" ], "startAt": "step" } } })", data ) );
	machine.player.Start( data, machine.library );
	EXPECT_EQ( machine.GetPlace(), 3.0f );
	EXPECT_FLOAT_EQ( machine.player.GetCrossfade().GetBlendPlayer()->GetPhase(), 0.5f );
}

TEST( AnimStateMachinePlayerTests, TheGroundSpeedFollowsTheFade )
{
	Machine machine( R"({ "from": "a", "to": "move", "trigger": "go", "fade": 1 }, { "from": "move", "to": "a", "trigger": "other", "fade": 1 })" );
	EXPECT_EQ( machine.player.GetGroundSpeed(), 0.0f );
	machine.player.SetParameter( "speed", 2.0f );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.25f );
	EXPECT_FLOAT_EQ( machine.player.GetGroundSpeed(), 2.0f * SmoothStep( 0.25f ) );
	machine.Advance( 0.75f );
	EXPECT_FLOAT_EQ( machine.player.GetGroundSpeed(), 2.0f );
	machine.player.SetTrigger( "other" );
	machine.Advance( 0.5f );
	EXPECT_FLOAT_EQ( machine.player.GetGroundSpeed(), 1.0f );
	machine.Advance( 0.5f );
	EXPECT_EQ( machine.player.GetGroundSpeed(), 0.0f );
}

TEST( AnimStateMachinePlayerTests, TwoPlayersOfTheSameStateMachineAreIndependent )
{
	Machine                machine( R"({ "from": "a", "to": "b", "trigger": "go" })" );
	AnimStateMachinePlayer other;
	other.Start( machine.data, machine.library );
	machine.player.SetTrigger( "go" );
	machine.Advance( 0.1f );
	other.Advance( 0.1f );
	EXPECT_EQ( machine.GetState(), "b" );
	EXPECT_EQ( other.GetState()->name, "a" );
}

// The state machine and the clips of the engine's humanoid
class HumanoidStatesTests : public testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_TRUE( ImportHumanoid( m_Source ) );
		ASSERT_TRUE( AnimStateMachine::ReadFile( kHumanoidStateMachine, m_Data ) );
		m_Player.Start( m_Data, m_Source.animationLib );
		m_Roughness.emplace( m_Source.skeleton );
		m_States = "stand";
	}

	// Note: In m/s. The same without fades gives more than 35
	static constexpr float kSmooth = 7.0f;

	SkeletonPose GetPose() const { return GetStatesPose( m_Player, m_Source.skeleton ); }

	// Note: How far a foot goes over the floor in that time, in meters, when the floor moves at the ground speed. Only the lowest foot counts, as
	// it is the one that holds the body, and only while it is on the ground
	float PlayAndGetSlide( float seconds )
	{
		constexpr float   kStep   = 1.0f / 120.0f;
		const char* const sides[] = { ".L", ".R" };
		float             slide   = 0.0f;
		std::vector<Vec3> last[2];
		for( float time = 0.0f; time < seconds; time += kStep )
		{
			for( u32 i = 0; i < 2; ++i )
			{
				last[i] = GetFootPoints( m_Source, GetPose(), sides[i] );
			}
			m_Player.Advance( kStep );

			const std::vector<Vec3> now[2] = { GetFootPoints( m_Source, GetPose(), sides[0] ), GetFootPoints( m_Source, GetPose(), sides[1] ) };
			const u32               foot   = now[0][GetLowest( now[0] )].y < now[1][GetLowest( now[1] )].y ? 0 : 1;
			const u64               lowest = GetLowest( now[foot] );
			const Vec3              moved  = now[foot][lowest] - last[foot][lowest];
			const float             floor  = m_Player.GetGroundSpeed() * kStep;
			if( now[foot][lowest].y < kGround && last[foot][lowest].y < kGround )
			{
				slide += hypotf( moved.x, moved.z - floor );
			}
		}
		return slide;
	}

	void Play( float seconds )
	{
		for( float time = 0.0f; time < seconds; time += kFrame )
		{
			m_Player.Advance( kFrame );
			m_Roughness->AddPose( GetStatesPose( m_Player, m_Source.skeleton ), kFrame );
			if( !m_States.ends_with( m_Player.GetState()->name ) )
			{
				m_States += " " + m_Player.GetState()->name;
			}
		}
	}

	ModelSource                  m_Source;
	AnimStateMachineData         m_Data;
	AnimStateMachinePlayer       m_Player;
	std::optional<TestRoughness> m_Roughness;
	std::string                  m_States;
};

TEST_F( HumanoidStatesTests, ItJumpsFallsLandsAndStands )
{
	Play( 0.5f );
	EXPECT_EQ( m_States, "stand" );

	m_Player.SetTrigger( "jump" );
	Play( kFrame );
	EXPECT_EQ( m_States, "stand jump" );
	m_Player.SetParameter( "bGrounded", false );
	Play( 0.3f );

	// Note: In the air it can't jump again, and that one is lost
	m_Player.SetTrigger( "jump" );
	Play( 0.5f );
	EXPECT_EQ( m_States, "stand jump fall" );

	m_Player.SetParameter( "bGrounded", true );
	Play( 1.0f );
	EXPECT_EQ( m_States, "stand jump fall land stand" );
	EXPECT_LT( m_Roughness->GetLargest(), kSmooth );
}

TEST_F( HumanoidStatesTests, ItMovesFallsOffAnEdgeAndGoesOnMoving )
{
	m_Player.SetParameter( "speed", 2.5f );
	Play( 0.5f );
	m_Player.SetParameter( "bGrounded", false );
	Play( 0.5f );
	m_Player.SetParameter( "bGrounded", true );
	Play( 0.5f );
	EXPECT_EQ( m_States, "stand move fall move" );
	m_Player.SetParameter( "speed", 0.0f );
	Play( 1.5f );
	EXPECT_EQ( m_States, "stand move fall move stand" );
	EXPECT_LT( m_Roughness->GetLargest(), kSmooth );
}

TEST_F( HumanoidStatesTests, ItStopsWithoutSlidingFromAnyMomentOfTheStep )
{
	constexpr int     kMoments  = 16;
	const float       speeds[]  = { 1.4f, 2.5f, 4.0f };
	const char* const clips[]   = { "walk", "jog", "run" };
	const float       longest[] = { 0.7f, 0.9f, 1.1f };
	for( u32 i = 0; i < 3; ++i )
	{
		const float length  = static_cast<float>( m_Source.animationLib.FindClip( clips[i] )->GetLength() );
		float       largest = 0.0f;
		for( int moment = 0; moment < kMoments; ++moment )
		{
			SCOPED_TRACE( std::string( clips[i] ) + " " + std::to_string( moment ) );
			m_Player.Start( m_Data, m_Source.animationLib );
			m_Player.SetParameter( "speed", speeds[i] );
			PlayAndGetSlide( 1.0f + length * static_cast<float>( moment ) / static_cast<float>( kMoments ) );
			EXPECT_EQ( m_Player.GetState()->name, "move" );

			m_Player.SetParameter( "speed", 0.0f );
			largest = Max( largest, PlayAndGetSlide( longest[i] ) );
			EXPECT_EQ( m_Player.GetState()->name, "stand" );
			EXPECT_EQ( m_Player.GetGroundSpeed(), 0.0f );
			EXPECT_EQ( m_Player.GetCrossfade().GetClipCount(), 1u );
		}

		// Note: Only for the walk, as in the others the feet barely rest on the ground
		if( i == 0 )
		{
			EXPECT_LT( largest, 0.08f );
		}
	}
}

TEST_F( HumanoidStatesTests, ItStartsWithoutSliding )
{
	for( const float speed : { 1.4f, 2.5f, 4.0f } )
	{
		m_Player.Start( m_Data, m_Source.animationLib );
		m_Player.SetParameter( "speed", speed );
		const float slide = PlayAndGetSlide( 0.5f );
		EXPECT_NEAR( m_Player.GetGroundSpeed(), speed, 1e-4f );
		if( speed == 1.4f )
		{
			EXPECT_LT( slide, 0.12f );
		}
	}
}

TEST_F( HumanoidStatesTests, ItDoesNotSlideWithOtherFades )
{
	constexpr int kMoments = 8;
	struct Limits
	{
		float fade;
		float start;
		float stop;
	};

	// Note: A longer fade slides more by itself. With the mark a bit before or after, each one slides more than this
	for( const auto& [fade, start, stop] : { Limits{ 0.1f, 0.1f, 0.08f }, Limits{ 0.2f, 0.12f, 0.08f }, Limits{ 0.3f, 0.15f, 0.1f } } )
	{
		SCOPED_TRACE( fade );
		for( AnimTransition& transition : m_Data.transitions )
		{
			transition.fadeSeconds = fade;
		}
		for( int moment = 0; moment < kMoments; ++moment )
		{
			m_Player.Start( m_Data, m_Source.animationLib );
			m_Player.SetParameter( "speed", 1.4f );
			EXPECT_LT( PlayAndGetSlide( 0.5f ), start );
			PlayAndGetSlide( static_cast<float>( moment ) / static_cast<float>( kMoments ) );
			m_Player.SetParameter( "speed", 0.0f );
			EXPECT_LT( PlayAndGetSlide( 0.8f ), stop );
			EXPECT_EQ( m_Player.GetState()->name, "stand" );
		}
	}
}

TEST_F( HumanoidStatesTests, ItCanSpeedUpAgainBeforeItStops )
{
	m_Player.SetParameter( "speed", 4.0f );
	Play( 1.0f );
	m_Player.SetParameter( "speed", 0.0f );
	Play( 0.1f );
	ASSERT_NE( m_Player.GetWaitingTransition(), nullptr );
	EXPECT_LT( m_Player.GetGroundSpeed(), 4.0f );
	m_Player.SetParameter( "speed", 4.0f );
	Play( 1.0f );
	EXPECT_EQ( m_States, "stand move" );
	EXPECT_NEAR( m_Player.GetGroundSpeed(), 4.0f, 1e-4f );
	EXPECT_LT( m_Roughness->GetLargest(), kSmooth );
}

TEST( AnimStateMachinePlayerTests, ABeastGoesThroughTheStatesOfTheHumanoid )
{
	AnimStateMachineData data;
	ASSERT_TRUE( AnimStateMachine::ReadFile( kHumanoidStateMachine, data ) );

	// Note: Its own skeleton, speeds and marks. Only the names of the clips and of the mark are the same. Each clip keeps the spine at another place
	SkeletonData beast;
	beast.bones = { BoneData{ "Spine" }, BoneData{ "Tail", 0 } };
	AnimationLibrary library;
	for( const char* name : { "idle", "walk", "jog", "run", "jump", "fall", "land" } )
	{
		library.clips.push_back( Machine::MakeClip( name, static_cast<float>( library.clips.size() ), 0.5 ) );
	}
	const float speeds[] = { 3.0f, 7.0f, 15.0f };
	for( u64 i = 0; i < 3; ++i )
	{
		library.clips[i + 1].groundSpeed = speeds[i];
		library.clips[i + 1].marks       = { { "feetTogether", library.clips[i + 1].GetTime( 0.1 ) } };
	}

	AnimStateMachinePlayer player;
	player.Start( data, library );
	std::string states;
	const auto  playFn = [&]( float seconds ) {
		for( float time = 0.0f; time < seconds; time += kFrame )
		{
			player.Advance( kFrame );
			if( !states.ends_with( player.GetState()->name ) )
			{
				states += " " + player.GetState()->name;
			}
		}
		return GetStatesPose( player, beast ).bones[0].position.x;
	};
	EXPECT_FLOAT_EQ( playFn( 0.5f ), 0.0f );
	for( u64 i = 0; i < 3; ++i )
	{
		player.SetParameter( "speed", speeds[i] );
		EXPECT_NEAR( playFn( 2.0f ), static_cast<float>( i + 1 ), 1e-4f );
		EXPECT_NEAR( player.GetGroundSpeed(), speeds[i], 1e-4f );
	}
	player.SetTrigger( "jump" );
	EXPECT_FLOAT_EQ( playFn( 0.2f ), 4.0f );
	player.SetParameter( "bGrounded", false );
	EXPECT_FLOAT_EQ( playFn( 1.0f ), 5.0f );
	player.SetParameter( "speed", 0.0f );
	player.SetParameter( "bGrounded", true );
	EXPECT_FLOAT_EQ( playFn( 0.2f ), 6.0f );
	EXPECT_FLOAT_EQ( playFn( 1.0f ), 0.0f );
	player.SetParameter( "speed", 7.0f );
	playFn( 1.0f );
	player.SetParameter( "speed", 0.0f );
	EXPECT_FLOAT_EQ( playFn( 2.0f ), 0.0f );
	EXPECT_EQ( states, " stand move jump fall land stand move stand" );
}
