#include "animStateMachine.h"

#include <core/system/log.h>
#include <core/utils/containers.h>

#include <json/json.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <utility>

RTTI_DEFINE_RESOURCE( AnimStateMachine,
                      RTTI_RESOURCE_FOLDER( "statemachines" ),
                      RTTI_RESOURCE_EXTENSIONS( ".statemachine" ) )

namespace
{
// Note: The file is written by hand, so a misspelled name is an error instead of being ignored
bool HasOnly( const Json::Value& value, const std::vector<std::string>& names, const std::string& owner )
{
	for( const std::string& name : value.getMemberNames() )
	{
		if( !Contains( names, name ) )
		{
			GAIA_ERROR( "State machine: {} has \"{}\", which doesn't exist", owner, name );
			return false;
		}
	}
	return true;
}

bool ReadParameters( const Json::Value& value, std::vector<AnimParameter>& outParameters )
{
	if( value.isNull() )
		return true;
	if( !value.isObject() )
	{
		GAIA_ERROR( "State machine: the parameters need a name each" );
		return false;
	}

	for( const std::string& name : value.getMemberNames() )
	{
		const Json::Value& start     = value[name];
		AnimParameter&     parameter = outParameters.emplace_back();
		parameter.name               = name;
		if( start.isNumeric() )
		{
			parameter.type  = AnimParameterType::Number;
			parameter.value = start.asFloat();
		}
		else if( start.isBool() )
		{
			parameter.type  = AnimParameterType::Bool;
			parameter.value = start.asBool() ? 1.0f : 0.0f;
		}
		else
		{
			GAIA_ERROR( "State machine: parameter {} isn't a number, true or false", name );
			return false;
		}
	}
	return true;
}

bool ReadTriggers( const Json::Value& array, std::vector<std::string>& outTriggers )
{
	if( !array.isNull() && !array.isArray() )
	{
		GAIA_ERROR( "State machine: the triggers aren't a list" );
		return false;
	}
	for( const Json::Value& value : array )
	{
		const std::string name = value.isString() ? value.asString() : "";
		if( name.empty() )
		{
			GAIA_ERROR( "State machine: trigger {} isn't a name", outTriggers.size() + 1 );
			return false;
		}
		if( Contains( outTriggers, name ) )
		{
			GAIA_ERROR( "State machine: trigger {} is repeated", name );
			return false;
		}
		outTriggers.push_back( name );
	}
	return true;
}

// Note: Without the key it stays empty
bool ReadName( const Json::Value& value, const std::string& what, std::string& outName )
{
	if( value.isNull() )
		return true;
	if( !value.isString() || value.asString().empty() )
	{
		GAIA_ERROR( "State machine: {} isn't a name", what );
		return false;
	}
	outName = value.asString();
	return true;
}

// Note: Each clip at its own speed
bool ReadSpeedClips( const Json::Value& clips, AnimState& outState )
{
	for( const Json::Value& value : clips )
	{
		const std::string clip = value.isString() ? value.asString() : "";
		if( clip.empty() || Contains( outState.speedClips, clip ) )
		{
			GAIA_ERROR( "State machine: clip {} of state {} isn't a name, or is repeated", outState.speedClips.size() + 1, outState.name );
			return false;
		}
		outState.speedClips.push_back( clip );
	}
	return true;
}

bool ReadBlend( const Json::Value& value, const AnimStateMachineData& data, AnimState& outState )
{
	const std::string parameter = value["blend"].isString() ? value["blend"].asString() : "";
	outState.blendParameter     = data.FindParameter( parameter );
	if( outState.blendParameter == AnimStateMachineData::kNotFound || data.parameters[outState.blendParameter].type != AnimParameterType::Number )
	{
		GAIA_ERROR( "State machine: state {} blends by \"{}\", which isn't a number of the parameters", outState.name, parameter );
		return false;
	}

	const Json::Value& clips = value["clips"];
	if( ( !clips.isObject() && !clips.isArray() ) || clips.empty() )
	{
		GAIA_ERROR( "State machine: state {} blends without clips", outState.name );
		return false;
	}
	if( !ReadName( value["startAt"], "startAt of state " + outState.name, outState.startMark ) )
		return false;
	if( clips.isArray() )
		return ReadSpeedClips( clips, outState );

	std::vector<BlendPoint>& points = outState.blend.points;
	for( const std::string& clip : clips.getMemberNames() )
	{
		if( !clips[clip].isNumeric() )
		{
			GAIA_ERROR( "State machine: clip {} of state {} needs a number", clip, outState.name );
			return false;
		}
		points.push_back( { clip, clips[clip].asFloat() } );
	}

	std::sort( points.begin(), points.end(), []( const BlendPoint& a, const BlendPoint& b ) { return a.value < b.value; } );
	for( u64 i = 1; i < points.size(); ++i )
	{
		if( points[i].value == points[i - 1].value )
		{
			GAIA_ERROR( "State machine: clips {} and {} of state {} have the same number", points[i - 1].clip, points[i].clip, outState.name );
			return false;
		}
	}
	return true;
}

bool ReadState( const Json::Value& value, const AnimStateMachineData& data, AnimState& outState )
{
	const std::string owner = "state " + outState.name;
	if( !value.isObject() || value.isMember( "clip" ) == value.isMember( "blend" ) )
	{
		GAIA_ERROR( "State machine: {} needs either a clip or a blend", owner );
		return false;
	}
	if( value.isMember( "blend" ) )
		return HasOnly( value, { "blend", "clips", "startAt" }, owner ) && ReadBlend( value, data, outState );

	if( !HasOnly( value, { "clip", "bLoop" }, owner ) )
		return false;

	const Json::Value& clip  = value["clip"];
	const Json::Value& bLoop = value["bLoop"];
	if( !clip.isString() || clip.asString().empty() )
	{
		GAIA_ERROR( "State machine: the clip of {} isn't a name", owner );
		return false;
	}
	if( !bLoop.isNull() && !bLoop.isBool() )
	{
		GAIA_ERROR( "State machine: bLoop of {} isn't true or false", owner );
		return false;
	}
	outState.clip  = clip.asString();
	outState.bLoop = bLoop.isNull() || bLoop.asBool();
	return true;
}

bool ReadStates( const Json::Value& json, AnimStateMachineData& outData )
{
	const Json::Value& states = json["states"];
	if( !states.isObject() || states.empty() )
	{
		GAIA_ERROR( "State machine: it has no states" );
		return false;
	}
	for( const std::string& name : states.getMemberNames() )
	{
		AnimState& state = outData.states.emplace_back();
		state.name       = name;
		if( !ReadState( states[name], outData, state ) )
			return false;
	}

	const std::string start = json["start"].isString() ? json["start"].asString() : "";
	outData.startState      = outData.FindState( start );
	if( outData.startState == AnimStateMachineData::kNotFound )
	{
		GAIA_ERROR( "State machine: it starts in \"{}\", which isn't a state", start );
		return false;
	}
	return true;
}

// Note: Like "bGrounded", "!bGrounded", "speed > 0.1" or "speed < 0.1"
bool ReadCondition( const std::string& text, const AnimStateMachineData& data, const std::string& owner, AnimCondition& outCondition )
{
	std::istringstream words( text );
	std::string        name;
	std::string        sign;
	words >> name >> sign;

	const bool bIsFalse = name.starts_with( "!" );
	if( bIsFalse )
	{
		name.erase( 0, 1 );
	}

	outCondition.parameter = data.FindParameter( name );
	if( outCondition.parameter == AnimStateMachineData::kNotFound )
	{
		GAIA_ERROR( "State machine: {} asks for \"{}\", which isn't a parameter", owner, name );
		return false;
	}

	if( data.parameters[outCondition.parameter].type == AnimParameterType::Number )
	{
		std::string rest;
		if( bIsFalse || ( sign != ">" && sign != "<" ) || !( words >> outCondition.value ) || words >> rest )
		{
			GAIA_ERROR( "State machine: {} has the condition \"{}\", but a number is compared like \"{} > 1\" or \"{} < 1\"", owner, text, name, name );
			return false;
		}
		outCondition.comparison = sign == ">" ? AnimComparison::Above : AnimComparison::Below;
		return true;
	}

	if( !sign.empty() )
	{
		GAIA_ERROR( "State machine: {} has the condition \"{}\", but yes or no is only asked like \"{}\" or \"!{}\"", owner, text, name, name );
		return false;
	}
	outCondition.comparison = bIsFalse ? AnimComparison::IsFalse : AnimComparison::IsTrue;
	return true;
}

bool ReadConditions( const Json::Value& array, const AnimStateMachineData& data, const std::string& owner, std::vector<AnimCondition>& outConditions )
{
	if( !array.isNull() && !array.isArray() )
	{
		GAIA_ERROR( "State machine: the conditions of {} aren't a list", owner );
		return false;
	}
	for( const Json::Value& condition : array )
	{
		if( !condition.isString() )
		{
			GAIA_ERROR( "State machine: a condition of {} isn't text", owner );
			return false;
		}
		if( !ReadCondition( condition.asString(), data, owner, outConditions.emplace_back() ) )
			return false;
	}
	return true;
}

// Note: The states of a transition, whose owner is only its number until they are known
bool ReadEnds( const Json::Value& value, const AnimStateMachineData& data, const std::string& owner, AnimTransition& outTransition )
{
	const std::string to = value["to"].isString() ? value["to"].asString() : "";
	outTransition.to     = data.FindState( to );
	if( outTransition.to == AnimStateMachineData::kNotFound )
	{
		GAIA_ERROR( "State machine: {} goes to \"{}\", which isn't a state", owner, to );
		return false;
	}
	if( !value.isMember( "from" ) )
		return true;

	const std::string from = value["from"].isString() ? value["from"].asString() : "";
	outTransition.from     = data.FindState( from );
	if( outTransition.from == AnimStateMachineData::kNotFound )
	{
		GAIA_ERROR( "State machine: {} comes from \"{}\", which isn't a state", owner, from );
		return false;
	}
	if( outTransition.from == outTransition.to )
	{
		GAIA_ERROR( "State machine: {} goes from {} to itself", owner, from );
		return false;
	}
	return true;
}

bool ReadTrigger( const Json::Value& value, const AnimStateMachineData& data, const std::string& owner, AnimTransition& outTransition )
{
	if( value.isNull() )
		return true;

	const std::string name = value.isString() ? value.asString() : "";
	outTransition.trigger  = data.FindTrigger( name );
	if( outTransition.trigger == AnimStateMachineData::kNotFound )
	{
		GAIA_ERROR( "State machine: {} waits for \"{}\", which isn't a trigger", owner, name );
		return false;
	}
	return true;
}

// Note: The mark that a transition waits for
bool ReadMark( const Json::Value& value, const AnimStateMachineData& data, const std::string& owner, AnimTransition& outTransition )
{
	if( !ReadName( value["at"], "at of " + owner, outTransition.mark ) || !ReadName( value["waitAt"], "waitAt of " + owner, outTransition.waitClip ) )
		return false;
	if( outTransition.mark.empty() && outTransition.waitClip.empty() )
		return true;

	if( outTransition.mark.empty() )
	{
		GAIA_ERROR( "State machine: {} has waitAt, but without at it doesn't wait", owner );
		return false;
	}
	if( outTransition.from == AnimTransition::kAnyState || !data.states[outTransition.from].HasBlend() )
	{
		GAIA_ERROR( "State machine: {} waits for a mark, so it has to come from a state with a blend", owner );
		return false;
	}
	if( outTransition.trigger != AnimTransition::kNoTrigger )
	{
		GAIA_ERROR( "State machine: {} waits for a mark, and its trigger would be over by then", owner );
		return false;
	}
	if( !outTransition.waitClip.empty() && !Contains( data.states[outTransition.from].GetClips(), outTransition.waitClip ) )
	{
		GAIA_ERROR( "State machine: {} waits at \"{}\", which isn't a clip of the state", owner, outTransition.waitClip );
		return false;
	}
	return true;
}

bool ReadTransition( const Json::Value& value, const AnimStateMachineData& data, u64 number, AnimTransition& outTransition )
{
	std::string owner = "transition " + std::to_string( number );
	if( !value.isObject() )
	{
		GAIA_ERROR( "State machine: {} isn't valid", owner );
		return false;
	}
	if( !HasOnly( value, { "from", "to", "trigger", "when", "fade", "bAtEnd", "at", "waitAt" }, owner ) || !ReadEnds( value, data, owner, outTransition ) )
		return false;

	const bool bFromAny = outTransition.from == AnimTransition::kAnyState;
	owner += ", from " + ( bFromAny ? "any state" : data.states[outTransition.from].name ) + " to " + data.states[outTransition.to].name + ",";
	if( !ReadTrigger( value["trigger"], data, owner, outTransition ) || !ReadConditions( value["when"], data, owner, outTransition.conditions ) || !ReadMark( value, data, owner, outTransition ) )
		return false;

	const Json::Value& fade   = value["fade"];
	const Json::Value& bAtEnd = value["bAtEnd"];
	if( !fade.isNull() && ( !fade.isNumeric() || fade.asFloat() < 0.0f ) )
	{
		GAIA_ERROR( "State machine: the fade of {} isn't a number of seconds", owner );
		return false;
	}
	if( !bAtEnd.isNull() && !bAtEnd.isBool() )
	{
		GAIA_ERROR( "State machine: bAtEnd of {} isn't true or false", owner );
		return false;
	}
	outTransition.fadeSeconds = fade.isNull() ? outTransition.fadeSeconds : fade.asFloat();
	outTransition.bAtEnd      = !bAtEnd.isNull() && bAtEnd.asBool();

	if( outTransition.bAtEnd && ( bFromAny || data.states[outTransition.from].HasBlend() || data.states[outTransition.from].bLoop ) )
	{
		GAIA_ERROR( "State machine: {} waits for the end, so it has to come from a state with a clip that isn't a loop", owner );
		return false;
	}

	const bool bWaits = outTransition.bAtEnd || !outTransition.mark.empty() || !outTransition.conditions.empty() || outTransition.trigger != AnimTransition::kNoTrigger;
	if( !bWaits )
	{
		GAIA_ERROR( "State machine: {} has nothing to wait for", owner );
		return false;
	}
	return true;
}

bool ReadTransitions( const Json::Value& array, AnimStateMachineData& outData )
{
	if( !array.isNull() && !array.isArray() )
	{
		GAIA_ERROR( "State machine: the transitions aren't a list" );
		return false;
	}
	for( const Json::Value& value : array )
	{
		AnimTransition& transition = outData.transitions.emplace_back();
		if( !ReadTransition( value, outData, outData.transitions.size(), transition ) )
			return false;
	}
	return true;
}

// Note: It can still play without that state, so it is only a warning
void ReportUnusedStates( const AnimStateMachineData& data )
{
	for( u32 state = 0; state < data.states.size(); ++state )
	{
		bool bUsed = state == data.startState;
		for( const AnimTransition& transition : data.transitions )
		{
			bUsed = bUsed || transition.to == state;
		}
		if( !bUsed )
		{
			GAIA_WARN( "State machine: no transition goes to state {}", data.states[state].name );
		}
	}
}
} // namespace

std::vector<std::string> AnimState::GetClips() const
{
	if( !HasBlend() )
		return { clip };

	std::vector<std::string> clips = speedClips;
	for( const BlendPoint& point : blend.points )
	{
		clips.push_back( point.clip );
	}
	return clips;
}

u32 AnimStateMachineData::FindParameter( std::string_view name ) const
{
	for( u32 i = 0; i < parameters.size(); ++i )
	{
		if( parameters[i].name == name )
			return i;
	}
	return kNotFound;
}

u32 AnimStateMachineData::FindTrigger( std::string_view name ) const
{
	const int index = IndexOf( triggers, name );
	return index >= 0 ? static_cast<u32>( index ) : kNotFound;
}

u32 AnimStateMachineData::FindState( std::string_view name ) const
{
	for( u32 i = 0; i < states.size(); ++i )
	{
		if( states[i].name == name )
			return i;
	}
	return kNotFound;
}

AnimStateMachine::AnimStateMachine( std::string_view path, ResourceState state )
    : Resource( path, state )
{
}

bool AnimStateMachine::ReadFile( std::string_view path, AnimStateMachineData& outData )
{
	std::ifstream file( std::filesystem::path( path ), std::ios::binary );
	return file.is_open() && ReadText( std::string( std::istreambuf_iterator<char>( file ), {} ), outData );
}

bool AnimStateMachine::ReadText( const std::string& text, AnimStateMachineData& outData )
{
	// Note: Otherwise the second of two states with the same name would replace the first
	Json::CharReaderBuilder builder;
	builder["rejectDupKeys"] = true;

	Json::Value                    json;
	std::string                    errors;
	const unique<Json::CharReader> reader( builder.newCharReader() );
	if( !reader->parse( text.data(), text.data() + text.size(), &json, &errors ) )
	{
		GAIA_ERROR( "State machine: it isn't valid JSON\n{}", errors );
		return false;
	}
	if( !json.isObject() )
	{
		GAIA_ERROR( "State machine: it isn't a .statemachine" );
		return false;
	}

	// Note: Each part names things of the ones before it
	AnimStateMachineData data;
	if( !HasOnly( json, { "parameters", "triggers", "start", "states", "transitions" }, "the file" ) || !ReadParameters( json["parameters"], data.parameters ) || !ReadTriggers( json["triggers"], data.triggers ) || !ReadStates( json, data ) || !ReadTransitions( json["transitions"], data ) )
		return false;

	ReportUnusedStates( data );
	outData = std::move( data );
	return true;
}

bool AnimStateMachine::LoadInternal()
{
	if( !ReadFile( GetPath(), m_Data ) )
	{
		GAIA_ERROR( "AnimStateMachine {}: {} isn't a valid state machine", GetName(), GetPath() );
		return false;
	}
	return true;
}

bool AnimStateMachine::UnloadInternal()
{
	m_Data = AnimStateMachineData();
	return true;
}
