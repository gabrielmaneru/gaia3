#include "testHelpers.h"
#include "testHumanoid.h"

#include <core/animation/animStateMachine.h>
#include <core/model/formats/fbxFile.h>
#include <core/system/resourceManager.h>

#include <gtest/gtest.h>

namespace
{
// Note: Puts the texts in a state machine with a state a, which is a loop, a state b, which isn't, and a state c, which blends
std::string MakeText( const std::string& transitions, const std::string& moreStates = "" )
{
	return R"({ "parameters": { "speed": 1, "bOn": false }, "triggers": [ "go" ], "start": "a", "states": {
		"a": { "clip": "one" }, "b": { "clip": "two", "bLoop": false }, "c": { "blend": "speed", "clips": { "three": 1 } })"
	       + moreStates + R"( }, "transitions": [ { "from": "a", "to": "b", "trigger": "go" }, { "from": "a", "to": "c", "trigger": "go" })" + ( transitions.empty() ? "" : ", " + transitions ) + " ] }";
}

void ExpectError( const std::string& text, const std::string& error )
{
	SCOPED_TRACE( text );
	LogCapture           log;
	AnimStateMachineData data;
	data.startState = 7;
	EXPECT_FALSE( AnimStateMachine::ReadText( text, data ) );
	EXPECT_TRUE( log.Contains( "error: State machine: " + error ) ) << log.GetOutput();

	// Note: A file that isn't valid doesn't change what there was
	EXPECT_EQ( data.startState, 7u );
	EXPECT_TRUE( data.states.empty() );
}

// Note: With only a condition, from a to b
void ExpectConditionError( const std::string& condition, const std::string& error )
{
	ExpectError( MakeText( R"({ "from": "a", "to": "b", "when": [ ")" + condition + "\" ] }" ), "transition 3, from a to b, " + error );
}
} // namespace

// The state machine of the engine's humanoid
class HumanoidStateMachineTests : public testing::Test
{
protected:
	void SetUp() override
	{
		LogCapture log;
		ASSERT_TRUE( AnimStateMachine::ReadFile( kHumanoidStateMachine, m_Data ) );
		EXPECT_EQ( log.GetOutput(), "" );
	}

	const AnimState& GetState( const char* name ) const
	{
		static const AnimState kNone;
		const u32              state = m_Data.FindState( name );
		EXPECT_NE( state, AnimStateMachineData::kNotFound ) << name;
		return state != AnimStateMachineData::kNotFound ? m_Data.states[state] : kNone;
	}

	// Note: The first one between them, or null
	const AnimTransition* FindTransition( u32 from, const char* to ) const
	{
		for( const AnimTransition& transition : m_Data.transitions )
		{
			if( transition.from == from && transition.to == m_Data.FindState( to ) )
				return &transition;
		}
		return nullptr;
	}

	AnimStateMachineData m_Data;
};

TEST_F( HumanoidStateMachineTests, HasItsParametersAndTriggers )
{
	ASSERT_EQ( m_Data.parameters.size(), 2u );
	ASSERT_NE( m_Data.FindParameter( "speed" ), AnimStateMachineData::kNotFound );
	ASSERT_NE( m_Data.FindParameter( "bGrounded" ), AnimStateMachineData::kNotFound );

	const AnimParameter& speed     = m_Data.parameters[m_Data.FindParameter( "speed" )];
	const AnimParameter& bGrounded = m_Data.parameters[m_Data.FindParameter( "bGrounded" )];
	EXPECT_EQ( speed.type, AnimParameterType::Number );
	EXPECT_EQ( speed.value, 0.0f );
	EXPECT_EQ( bGrounded.type, AnimParameterType::Bool );
	EXPECT_EQ( bGrounded.value, 1.0f );
	EXPECT_EQ( m_Data.triggers, std::vector<std::string>{ "jump" } );
}

TEST_F( HumanoidStateMachineTests, HasItsStates )
{
	ASSERT_EQ( m_Data.states.size(), 5u );
	EXPECT_EQ( m_Data.states[m_Data.startState].name, "stand" );

	EXPECT_EQ( GetState( "stand" ).clip, "idle" );
	EXPECT_TRUE( GetState( "stand" ).bLoop );
	EXPECT_EQ( GetState( "jump" ).clip, "jump" );
	EXPECT_FALSE( GetState( "jump" ).bLoop );
	EXPECT_EQ( GetState( "fall" ).clip, "fall" );
	EXPECT_TRUE( GetState( "fall" ).bLoop );
	EXPECT_EQ( GetState( "land" ).clip, "land" );
	EXPECT_FALSE( GetState( "land" ).bLoop );

	const AnimState& move = GetState( "move" );
	EXPECT_TRUE( move.clip.empty() );
	EXPECT_EQ( move.blendParameter, m_Data.FindParameter( "speed" ) );
	EXPECT_TRUE( move.blend.points.empty() );
	EXPECT_EQ( move.speedClips, ( std::vector<std::string>{ "walk", "jog", "run" } ) );
	EXPECT_EQ( move.startMark, "feetTogether" );
}

TEST_F( HumanoidStateMachineTests, HasItsTransitions )
{
	EXPECT_EQ( m_Data.transitions.size(), 11u );

	const AnimTransition* jump = FindTransition( AnimTransition::kAnyState, "jump" );
	ASSERT_NE( jump, nullptr );
	EXPECT_EQ( jump->fadeSeconds, 0.1f );
	EXPECT_FALSE( jump->bAtEnd );
	EXPECT_EQ( jump->trigger, m_Data.FindTrigger( "jump" ) );
	ASSERT_EQ( jump->conditions.size(), 1u );
	EXPECT_EQ( jump->conditions[0].parameter, m_Data.FindParameter( "bGrounded" ) );
	EXPECT_EQ( jump->conditions[0].comparison, AnimComparison::IsTrue );

	const AnimTransition* start = FindTransition( m_Data.FindState( "stand" ), "move" );
	ASSERT_NE( start, nullptr );
	EXPECT_EQ( start->trigger, AnimTransition::kNoTrigger );
	ASSERT_EQ( start->conditions.size(), 1u );
	EXPECT_EQ( start->conditions[0].parameter, m_Data.FindParameter( "speed" ) );
	EXPECT_EQ( start->conditions[0].comparison, AnimComparison::Above );
	EXPECT_EQ( start->conditions[0].value, 0.1f );

	const AnimTransition* stop = FindTransition( m_Data.FindState( "move" ), "stand" );
	ASSERT_NE( stop, nullptr );
	EXPECT_EQ( stop->conditions[0].comparison, AnimComparison::Below );
	EXPECT_EQ( stop->mark, "feetTogether" );
	EXPECT_EQ( stop->waitClip, "walk" );

	const AnimTransition* drop = FindTransition( m_Data.FindState( "stand" ), "fall" );
	ASSERT_NE( drop, nullptr );
	EXPECT_EQ( drop->conditions[0].comparison, AnimComparison::IsFalse );

	const AnimTransition* fall = FindTransition( m_Data.FindState( "jump" ), "fall" );
	ASSERT_NE( fall, nullptr );
	EXPECT_TRUE( fall->bAtEnd );
	EXPECT_TRUE( fall->conditions.empty() );
}

TEST_F( HumanoidStateMachineTests, ItsClipsAreInTheModel )
{
	ModelSource humanoid;
	ASSERT_TRUE( FbxFile::Import( kHumanoidModel, humanoid ) );
	for( const AnimState& state : m_Data.states )
	{
		for( const std::string& clip : state.GetClips() )
		{
			EXPECT_NE( humanoid.animationLib.FindClip( clip ), nullptr ) << clip;
		}
	}

	// Note: Where Find Steps of the Model Editor finds the steps
	for( const std::string& name : GetState( "move" ).speedClips )
	{
		const AnimationClip* clip = humanoid.animationLib.FindClip( name );
		ASSERT_NE( clip, nullptr ) << name;
		EXPECT_FLOAT_EQ( clip->groundSpeed, name == "walk" ? 1.4f : name == "jog" ? 2.5f
		                                                                          : 4.0f );
		ASSERT_EQ( clip->marks.size(), 2u ) << name;
		EXPECT_EQ( clip->marks[0].name, "feetTogether" );
		EXPECT_EQ( clip->marks[1].name, "feetTogether" );
	}
}

TEST( AnimStateMachineTests, WhatIsLeftOutHasADefault )
{
	LogCapture           log;
	AnimStateMachineData data;
	ASSERT_TRUE( AnimStateMachine::ReadText( R"({ "start": "only", "states": { "only": { "clip": "one" } } })", data ) );
	EXPECT_EQ( log.GetOutput(), "" );
	EXPECT_TRUE( data.parameters.empty() );
	EXPECT_TRUE( data.transitions.empty() );
	EXPECT_TRUE( data.states[0].bLoop );

	ASSERT_TRUE( AnimStateMachine::ReadText( MakeText( "" ), data ) );
	EXPECT_EQ( data.transitions[0].fadeSeconds, AnimTransition().fadeSeconds );
	EXPECT_FALSE( data.transitions[0].bAtEnd );
}

TEST( AnimStateMachineTests, TheClipsOfABlendGoInOrder )
{
	AnimStateMachineData data;
	ASSERT_TRUE( AnimStateMachine::ReadText( R"({ "parameters": { "speed": 0 }, "start": "a", "states": {
		"a": { "blend": "speed", "clips": { "fast": 4, "back": -1.5, "slow": 1 } } } })",
	                                         data ) );
	const std::vector<BlendPoint>& points = data.states[0].blend.points;
	ASSERT_EQ( points.size(), 3u );
	EXPECT_EQ( points[0].clip, "back" );
	EXPECT_EQ( points[1].clip, "slow" );
	EXPECT_EQ( points[2].clip, "fast" );
}

TEST( AnimStateMachineTests, AFileThatIsNotAStateMachineGivesAnError )
{
	ExpectError( "", "it isn't valid JSON" );
	ExpectError( "{", "it isn't valid JSON" );
	ExpectError( "[]", "it isn't a .statemachine" );
	ExpectError( "{}", "it has no states" );
	ExpectError( R"({ "states": {} })", "it has no states" );
	ExpectError( R"({ "sates": {} })", "the file has \"sates\", which doesn't exist" );
	ExpectError( R"({ "states": { "a": { "clip": "one" } } })", "it starts in \"\", which isn't a state" );
	ExpectError( R"({ "start": "b", "states": { "a": { "clip": "one" } } })", "it starts in \"b\", which isn't a state" );
	ExpectError( R"({ "start": "a", "states": { "a": { "clip": "one" } }, "transitions": {} })", "the transitions aren't a list" );

	AnimStateMachineData data;
	EXPECT_FALSE( AnimStateMachine::ReadFile( "missing.statemachine", data ) );
}

TEST( AnimStateMachineTests, AnErrorOfTheTextHasItsLine )
{
	LogCapture           log;
	AnimStateMachineData data;
	EXPECT_FALSE( AnimStateMachine::ReadText( "{\n\"start\": \"a\",\n\"states\": oops }", data ) );
	EXPECT_TRUE( log.Contains( "Line 3" ) ) << log.GetOutput();
}

TEST( AnimStateMachineTests, AWrongParameterGivesAnError )
{
	ExpectError( R"({ "parameters": [ "speed" ] })", "the parameters need a name each" );
	ExpectError( R"({ "parameters": { "speed": "fast" } })", "parameter speed isn't a number, true or false" );
	ExpectError( R"({ "parameters": { "speed": null } })", "parameter speed isn't a number" );
	ExpectError( R"({ "parameters": { "speed": 0, "speed": 1 } })", "it isn't valid JSON" );
}

TEST( AnimStateMachineTests, AWrongTriggerGivesAnError )
{
	ExpectError( R"({ "triggers": "jump" })", "the triggers aren't a list" );
	ExpectError( R"({ "triggers": [ "jump", 1 ] })", "trigger 2 isn't a name" );
	ExpectError( R"({ "triggers": [ "" ] })", "trigger 1 isn't a name" );
	ExpectError( R"({ "triggers": [ "jump", "roll", "jump" ] })", "trigger jump is repeated" );
	ExpectError( MakeText( R"({ "from": "a", "to": "b", "trigger": "og" })" ), "transition 3, from a to b, waits for \"og\", which isn't a trigger" );
	ExpectError( MakeText( R"({ "from": "a", "to": "b", "trigger": [ "go" ] })" ), "transition 3, from a to b, waits for \"\", which isn't a trigger" );

	// Note: A parameter isn't a trigger, and a trigger isn't a condition
	ExpectError( MakeText( R"({ "from": "a", "to": "b", "trigger": "bOn" })" ), "transition 3, from a to b, waits for \"bOn\", which isn't a trigger" );
	ExpectConditionError( "go", "asks for \"go\", which isn't a parameter" );
}

TEST( AnimStateMachineTests, AWrongStateGivesAnError )
{
	ExpectError( MakeText( "", R"(, "d": "one")" ), "state d needs either a clip or a blend" );
	ExpectError( MakeText( "", R"(, "d": {})" ), "state d needs either a clip or a blend" );
	ExpectError( MakeText( "", R"(, "d": { "clip": "one", "blend": "speed" })" ), "state d needs either a clip or a blend" );
	ExpectError( MakeText( "", R"(, "d": { "clip": "one", "loop": true })" ), "state d has \"loop\", which doesn't exist" );
	ExpectError( MakeText( "", R"(, "d": { "clip": 1 })" ), "the clip of state d isn't a name" );
	ExpectError( MakeText( "", R"(, "d": { "clip": "" })" ), "the clip of state d isn't a name" );
	ExpectError( MakeText( "", R"(, "d": { "clip": "one", "bLoop": 1 })" ), "bLoop of state d isn't true or false" );

	// Note: Two with the same name
	ExpectError( MakeText( "", R"(, "a": { "clip": "two" })" ), "it isn't valid JSON" );
}

TEST( AnimStateMachineTests, AWrongBlendGivesAnError )
{
	ExpectError( MakeText( "", R"(, "d": { "blend": "sped", "clips": { "one": 1 } })" ), "state d blends by \"sped\", which isn't a number of the parameters" );
	ExpectError( MakeText( "", R"(, "d": { "blend": "bOn", "clips": { "one": 1 } })" ), "state d blends by \"bOn\", which isn't a number of the parameters" );
	ExpectError( MakeText( "", R"(, "d": { "blend": "speed" })" ), "state d blends without clips" );
	ExpectError( MakeText( "", R"(, "d": { "blend": "speed", "clips": {} })" ), "state d blends without clips" );
	ExpectError( MakeText( "", R"(, "d": { "blend": "speed", "clips": { "one": "fast" } })" ), "clip one of state d needs a number" );
	ExpectError( MakeText( "", R"(, "d": { "blend": "speed", "clips": { "one": 1, "two": 2, "zero": 1 } })" ), "clips one and zero of state d have the same number" );
	ExpectError( MakeText( "", R"(, "d": { "blend": "speed", "clips": { "one": 1 }, "startAt": 1 })" ), "startAt of state d isn't a name" );
	ExpectError( MakeText( "", R"(, "d": { "blend": "speed", "clips": [] })" ), "state d blends without clips" );
	ExpectError( MakeText( "", R"(, "d": { "blend": "speed", "clips": [ "one", 2 ] })" ), "clip 2 of state d isn't a name, or is repeated" );
	ExpectError( MakeText( "", R"(, "d": { "blend": "speed", "clips": [ "one", "one" ] })" ), "clip 2 of state d isn't a name, or is repeated" );
	ExpectError( MakeText( "", R"(, "d": { "blend": "speed", "clips": { "one": 1 }, "bLoop": false })" ), "state d has \"bLoop\", which doesn't exist" );
}

TEST( AnimStateMachineTests, AWrongTransitionGivesAnError )
{
	ExpectError( MakeText( "1" ), "transition 3 isn't valid" );
	ExpectError( MakeText( R"({ "to": "b", "wen": [ "go" ] })" ), "transition 3 has \"wen\", which doesn't exist" );
	ExpectError( MakeText( R"({ "from": "a", "trigger": "go" })" ), "transition 3 goes to \"\", which isn't a state" );
	ExpectError( MakeText( R"({ "from": "a", "to": "d", "trigger": "go" })" ), "transition 3 goes to \"d\", which isn't a state" );
	ExpectError( MakeText( R"({ "from": "d", "to": "a", "trigger": "go" })" ), "transition 3 comes from \"d\", which isn't a state" );
	ExpectError( MakeText( R"({ "from": [ "a" ], "to": "b", "trigger": "go" })" ), "transition 3 comes from \"\", which isn't a state" );
	ExpectError( MakeText( R"({ "from": "a", "to": "a", "trigger": "go" })" ), "transition 3 goes from a to itself" );
	ExpectError( MakeText( R"({ "from": "a", "to": "b" })" ), "transition 3, from a to b, has nothing to wait for" );
	ExpectError( MakeText( R"({ "to": "b", "when": [] })" ), "transition 3, from any state to b, has nothing to wait for" );
	ExpectError( MakeText( R"({ "to": "b", "when": "go" })" ), "the conditions of transition 3, from any state to b, aren't a list" );
	ExpectError( MakeText( R"({ "to": "b", "when": [ 1 ] })" ), "a condition of transition 3, from any state to b, isn't text" );
	ExpectError( MakeText( R"({ "to": "b", "trigger": "go", "fade": -1 })" ), "the fade of transition 3, from any state to b, isn't a number of seconds" );
	ExpectError( MakeText( R"({ "to": "b", "trigger": "go", "fade": "long" })" ), "the fade of transition 3" );
	ExpectError( MakeText( R"({ "from": "b", "to": "a", "bAtEnd": 1 })" ), "bAtEnd of transition 3, from b to a, isn't true or false" );
}

TEST( AnimStateMachineTests, OnlyAClipThatEndsCanWaitForItsEnd )
{
	const std::string error = "waits for the end, so it has to come from a state with a clip that isn't a loop";
	ExpectError( MakeText( R"({ "from": "a", "to": "b", "bAtEnd": true })" ), "transition 3, from a to b, " + error );
	ExpectError( MakeText( R"({ "from": "c", "to": "b", "bAtEnd": true })" ), "transition 3, from c to b, " + error );
	ExpectError( MakeText( R"({ "to": "b", "bAtEnd": true })" ), "transition 3, from any state to b, " + error );

	AnimStateMachineData data;
	ASSERT_TRUE( AnimStateMachine::ReadText( MakeText( R"({ "from": "b", "to": "a", "bAtEnd": true })" ), data ) );
	EXPECT_TRUE( data.transitions[2].bAtEnd );
}

TEST( AnimStateMachineTests, OnlyABlendCanWaitForAMark )
{
	AnimStateMachineData data;
	ASSERT_TRUE( AnimStateMachine::ReadText( MakeText( R"({ "from": "c", "to": "b", "at": "step" }, { "from": "c", "to": "a", "at": "step", "waitAt": "three" })" ), data ) );
	EXPECT_EQ( data.transitions[0].mark, "" );
	EXPECT_EQ( data.transitions[2].mark, "step" );
	EXPECT_EQ( data.transitions[2].waitClip, "" );
	EXPECT_EQ( data.transitions[3].waitClip, "three" );

	for( const char* mark : { "0.5", "\"\"", "[ \"step\" ]" } )
	{
		ExpectError( MakeText( R"({ "from": "c", "to": "b", "at": )" + std::string( mark ) + " }" ), "at of transition 3, from c to b, isn't a name" );
	}
	ExpectError( MakeText( R"({ "from": "c", "to": "b", "at": "step", "waitAt": 1.4 })" ), "waitAt of transition 3, from c to b, isn't a name" );
	ExpectError( MakeText( R"({ "from": "c", "to": "b", "at": "step", "waitAt": "one" })" ), "transition 3, from c to b, waits at \"one\", which isn't a clip of the state" );
	ExpectError( MakeText( R"({ "from": "c", "to": "b", "when": [ "bOn" ], "waitAt": "three" })" ), "transition 3, from c to b, has waitAt, but without at it doesn't wait" );
	ExpectError( MakeText( R"({ "from": "a", "to": "b", "at": "step" })" ), "transition 3, from a to b, waits for a mark, so it has to come from a state with a blend" );
	ExpectError( MakeText( R"({ "to": "b", "at": "step" })" ), "transition 3, from any state to b, waits for a mark, so" );
	ExpectError( MakeText( R"({ "from": "c", "to": "b", "trigger": "go", "at": "step" })" ), "transition 3, from c to b, waits for a mark, and its trigger would be over by then" );
	ExpectError( MakeText( R"({ "from": "c", "to": "b", "atPhase": [ 0.5 ] })" ), "transition 3 has \"atPhase\", which doesn't exist" );
}

TEST( AnimStateMachineTests, AWrongConditionGivesAnError )
{
	ExpectConditionError( "", "asks for \"\", which isn't a parameter" );
	ExpectConditionError( "sped > 1", "asks for \"sped\", which isn't a parameter" );
	ExpectConditionError( "speed>1", "asks for \"speed>1\", which isn't a parameter" );

	for( const char* condition : { "speed", "!speed", "speed >", "speed > fast", "speed >= 1", "speed > 1 2", "speed > 1x", "!speed > 1" } )
	{
		ExpectConditionError( condition, "has the condition \"" + std::string( condition ) + "\"" );
	}
	ExpectConditionError( "bOn > 1", "has the condition \"bOn > 1\", but yes or no is only asked like \"bOn\" or \"!bOn\"" );
	ExpectConditionError( "bOn now", "has the condition \"bOn now\"" );
}

TEST( AnimStateMachineTests, AStateThatNothingGoesToGivesAWarning )
{
	LogCapture           log;
	AnimStateMachineData data;
	EXPECT_TRUE( AnimStateMachine::ReadText( MakeText( "", R"(, "d": { "clip": "one" })" ), data ) );
	EXPECT_EQ( log.GetOutput(), "warning: State machine: no transition goes to state d\n" );
	EXPECT_EQ( data.states.size(), 4u );
}

TEST( AnimStateMachineTests, TheManagerFindsAndLoadsIt )
{
	ScopedTempDir directory;
	directory.Write( "characters/testRobot/testRobot.statemachine", MakeText( "" ) );
	directory.Write( "statemachines/testBroken.statemachine", "{}" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );
	const shared<AnimStateMachine> robot = manager.FindResource<AnimStateMachine>( "testRobot", true );
	ASSERT_NE( robot, nullptr );
	EXPECT_EQ( robot->GetData().states.size(), 3u );
	EXPECT_TRUE( robot->Unload() );
	EXPECT_TRUE( robot->GetData().states.empty() );

	LogCapture log;
	EXPECT_EQ( manager.FindResource<AnimStateMachine>( "testBroken", true ), nullptr );
	EXPECT_TRUE( log.Contains( "error: AnimStateMachine testBroken" ) );
}
