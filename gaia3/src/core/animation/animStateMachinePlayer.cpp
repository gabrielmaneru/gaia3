#include "animStateMachinePlayer.h"

#include <core/math/mathHelpers.h>
#include <core/utils/containers.h>

namespace
{
// Note: The phase goes back to 0 after 1
bool HasPassed( float phase, float before, float now )
{
	return before <= now ? before < phase && phase <= now : before < phase || phase <= now;
}
} // namespace

void AnimStateMachinePlayer::Start( const AnimStateMachineData& data )
{
	m_Data              = &data;
	m_LastTransition    = nullptr;
	m_WaitingTransition = nullptr;
	m_Triggers.clear();
	m_Values.clear();
	for( const AnimParameter& parameter : data.parameters )
	{
		m_Values.push_back( parameter.value );
	}
	PlayState( data.startState, 0.0f );
}

bool AnimStateMachinePlayer::SetParameter( std::string_view name, float value )
{
	return SetValue( name, AnimParameterType::Number, value );
}

bool AnimStateMachinePlayer::SetParameter( std::string_view name, bool bValue )
{
	return SetValue( name, AnimParameterType::Bool, bValue ? 1.0f : 0.0f );
}

bool AnimStateMachinePlayer::SetTrigger( std::string_view name )
{
	const u32 trigger = m_Data != nullptr ? m_Data->FindTrigger( name ) : AnimStateMachineData::kNotFound;
	if( trigger == AnimStateMachineData::kNotFound )
		return false;

	if( !Contains( m_Triggers, trigger ) )
	{
		m_Triggers.push_back( trigger );
	}
	return true;
}

void AnimStateMachinePlayer::Advance( float deltaTime, const AnimationLibrary& library )
{
	if( m_Data == nullptr )
		return;

	m_WaitingTransition = nullptr;
	for( const AnimTransition& transition : m_Data->transitions )
	{
		if( !IsAsked( transition ) )
			continue;

		if( IsReady( transition, library ) )
		{
			PlayState( transition.to, GetFadeSeconds( transition, library ) );
			m_LastTransition    = &transition;
			m_WaitingTransition = nullptr;
			break;
		}
		if( m_WaitingTransition == nullptr && !transition.phases.empty() )
		{
			m_WaitingTransition = &transition;
		}
	}
	m_Triggers.clear();

	const AnimState& state = m_Data->states[m_State];
	if( state.clip.empty() )
	{
		const bool bWaits = m_WaitingTransition != nullptr && m_WaitingTransition->waitValue.has_value();
		m_Crossfade.SetBlendValue( bWaits ? *m_WaitingTransition->waitValue : m_Values[state.blendParameter] );
		m_LastPhase = m_Crossfade.GetBlendPlayer()->GetPhase();
	}
	m_Crossfade.Advance( deltaTime, library );
}

bool AnimStateMachinePlayer::SetValue( std::string_view name, AnimParameterType type, float value )
{
	const u32 parameter = m_Data != nullptr ? m_Data->FindParameter( name ) : AnimStateMachineData::kNotFound;
	if( parameter == AnimStateMachineData::kNotFound || m_Data->parameters[parameter].type != type )
		return false;

	m_Values[parameter] = value;
	return true;
}

bool AnimStateMachinePlayer::IsAsked( const AnimTransition& transition ) const
{
	const bool bFromHere = transition.from == m_State || ( transition.from == AnimTransition::kAnyState && transition.to != m_State );
	if( !bFromHere )
		return false;
	if( transition.trigger != AnimTransition::kNoTrigger && !Contains( m_Triggers, transition.trigger ) )
		return false;

	for( const AnimCondition& condition : transition.conditions )
	{
		if( !IsTrue( condition ) )
			return false;
	}
	return true;
}

bool AnimStateMachinePlayer::IsReady( const AnimTransition& transition, const AnimationLibrary& library ) const
{
	if( !transition.phases.empty() )
	{
		// Note: First it reaches the value to wait at, as it could be running when that moment comes
		const BlendPlayer& blend = *m_Crossfade.GetBlendPlayer();
		if( transition.waitValue.has_value() && blend.GetValue() != *transition.waitValue )
			return false;

		for( const float phase : transition.phases )
		{
			if( HasPassed( phase, m_LastPhase, blend.GetPhase() ) )
				return true;
		}
		return false;
	}
	if( !transition.bAtEnd )
		return true;

	// Note: A clip that the model doesn't have is over at once, or it would wait forever
	const AnimationClip* clip = library.FindClip( m_Data->states[m_State].clip );
	return clip == nullptr || clip->GetLength() - m_Crossfade.GetTime() <= static_cast<double>( GetFadeSeconds( transition, library ) );
}

bool AnimStateMachinePlayer::IsTrue( const AnimCondition& condition ) const
{
	const float value = m_Values[condition.parameter];
	switch( condition.comparison )
	{
	case AnimComparison::IsTrue:
		return value != 0.0f;
	case AnimComparison::IsFalse:
		return value == 0.0f;
	case AnimComparison::Above:
		return value > condition.value;
	case AnimComparison::Below:
		return value < condition.value;
	}
	return false;
}

float AnimStateMachinePlayer::GetFadeSeconds( const AnimTransition& transition, const AnimationLibrary& library ) const
{
	const AnimationClip* clip = transition.bAtEnd ? library.FindClip( m_Data->states[m_State].clip ) : nullptr;
	return clip != nullptr ? Min( transition.fadeSeconds, static_cast<float>( clip->GetLength() ) * 0.5f ) : transition.fadeSeconds;
}

void AnimStateMachinePlayer::PlayState( u32 state, float fadeSeconds )
{
	m_State                  = state;
	const AnimState& started = m_Data->states[state];
	if( started.clip.empty() )
	{
		const bool bGoesOn = m_Crossfade.GetBlendPlayer() != nullptr;
		m_Crossfade.Play( started.blend, m_Values[started.blendParameter], fadeSeconds );
		if( !bGoesOn )
		{
			m_Crossfade.SetBlendPhase( started.startPhase );
		}
	}
	else
	{
		m_Crossfade.Play( started.clip, fadeSeconds );
		m_Crossfade.SetLoop( started.bLoop );
	}
}
