#include "animStateMachinePlayer.h"

#include <core/math/mathHelpers.h>
#include <core/utils/containers.h>

#include <algorithm>
#include <math.h>

namespace
{
// Note: The phase goes back to 0 after 1
bool HasPassed( float phase, float before, float now )
{
	return before <= now ? before < phase && phase <= now : before < phase || phase <= now;
}

// Note: The points of a blend by speed. A clip without a speed can't have a place in it, and neither can a second one with the same
BlendSpace GetBlendSpace( const AnimState& state, const AnimationLibrary& library )
{
	BlendSpace space = state.blend;
	for( const std::string& name : state.speedClips )
	{
		const AnimationClip* clip  = library.FindClip( name );
		bool                 bFits = clip != nullptr && clip->groundSpeed > 0.0f;
		for( const BlendPoint& point : space.points )
		{
			bFits = bFits && point.value != clip->groundSpeed;
		}
		if( bFits )
		{
			space.points.push_back( { name, clip->groundSpeed } );
		}
	}
	std::sort( space.points.begin(), space.points.end(), []( const BlendPoint& a, const BlendPoint& b ) { return a.value < b.value; } );
	return space;
}

const BlendPoint* FindPoint( const BlendSpace& space, std::string_view clip )
{
	for( const BlendPoint& point : space.points )
	{
		if( point.clip == clip )
			return &point;
	}
	return nullptr;
}

// Note: The phase where a fade starts for its middle to fall on the mark
float GetFadePhase( const AnimationClip& clip, const AnimationClip::Mark& mark, float fadeSeconds, double stepRate )
{
	if( clip.stop <= clip.start )
		return 0.0f;

	const double phase = static_cast<double>( mark.time - clip.start ) / static_cast<double>( clip.stop - clip.start ) - static_cast<double>( fadeSeconds ) * 0.5 * stepRate;
	return static_cast<float>( phase - floor( phase ) );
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

	// Note: Without the clips yet. The first Advance starts it again with them
	m_LastLibrary = nullptr;
	PlayState( data.startState, 0.0f, AnimationLibrary() );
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

	if( m_LastLibrary == nullptr )
	{
		PlayState( m_State, 0.0f, library );
	}
	else if( m_LastLibrary != &library )
	{
		m_Crossfade.SetBlendSpace( GetBlendSpace( m_Data->states[m_State], library ) );
	}
	m_LastLibrary = &library;

	m_WaitingTransition = nullptr;
	for( const AnimTransition& transition : m_Data->transitions )
	{
		if( !IsAsked( transition ) )
			continue;

		if( IsReady( transition, library ) )
		{
			PlayState( transition.to, GetFadeSeconds( transition, library ), library );
			m_LastTransition    = &transition;
			m_WaitingTransition = nullptr;
			break;
		}
		if( m_WaitingTransition == nullptr && !transition.mark.empty() )
		{
			m_WaitingTransition = &transition;
		}
	}
	m_Triggers.clear();

	const AnimState& state = m_Data->states[m_State];
	if( state.HasBlend() )
	{
		const BlendPlayer& blend     = *m_Crossfade.GetBlendPlayer();
		const BlendPoint*  waitPoint = m_WaitingTransition != nullptr ? FindPoint( blend.GetSpace(), m_WaitingTransition->waitClip ) : nullptr;
		m_Crossfade.SetBlendValue( waitPoint != nullptr ? waitPoint->value : m_Values[state.blendParameter] );
		m_LastPhase = blend.GetPhase();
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
	if( !transition.mark.empty() )
	{
		// Note: Without the mark it would wait forever
		const AnimationClip* marked = GetMarkedClip( transition, library );
		if( marked == nullptr )
			return true;

		// Note: First it reaches the clip to wait at, as it could be running when that moment comes
		const BlendPlayer& blend     = *m_Crossfade.GetBlendPlayer();
		const BlendPoint*  waitPoint = FindPoint( blend.GetSpace(), transition.waitClip );
		if( waitPoint != nullptr && blend.GetValue() != waitPoint->value )
			return false;

		for( const AnimationClip::Mark& mark : marked->marks )
		{
			const float phase = GetFadePhase( *marked, mark, transition.fadeSeconds, blend.GetStepRate( library ) );
			if( mark.name == transition.mark && HasPassed( phase, m_LastPhase, blend.GetPhase() ) )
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

void AnimStateMachinePlayer::PlayState( u32 state, float fadeSeconds, const AnimationLibrary& library )
{
	m_State                  = state;
	const AnimState& started = m_Data->states[state];
	if( started.HasBlend() )
	{
		const bool bGoesOn = m_Crossfade.GetBlendPlayer() != nullptr && m_LastLibrary != nullptr;
		m_Crossfade.Play( GetBlendSpace( started, library ), m_Values[started.blendParameter], fadeSeconds );

		const BlendPlayer&         blend = *m_Crossfade.GetBlendPlayer();
		const AnimationClip*       clip  = blend.GetMainPoint() != nullptr ? library.FindClip( blend.GetMainPoint()->clip ) : nullptr;
		const AnimationClip::Mark* mark  = clip != nullptr ? clip->FindMark( started.startMark ) : nullptr;
		if( mark != nullptr && !bGoesOn )
		{
			m_Crossfade.SetBlendPhase( GetFadePhase( *clip, *mark, fadeSeconds, blend.GetStepRate( library ) ) );
		}
	}
	else
	{
		m_Crossfade.Play( started.clip, fadeSeconds );
		m_Crossfade.SetLoop( started.bLoop );
	}
}

const AnimationClip* AnimStateMachinePlayer::GetMarkedClip( const AnimTransition& transition, const AnimationLibrary& library ) const
{
	const BlendPlayer&   blend = *m_Crossfade.GetBlendPlayer();
	const BlendPoint*    point = transition.waitClip.empty() ? blend.GetMainPoint() : FindPoint( blend.GetSpace(), transition.waitClip );
	const AnimationClip* clip  = point != nullptr ? library.FindClip( point->clip ) : nullptr;
	return clip != nullptr && clip->FindMark( transition.mark ) != nullptr ? clip : nullptr;
}
