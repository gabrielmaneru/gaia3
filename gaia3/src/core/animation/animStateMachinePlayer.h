#pragma once

#include <core/animation/animStateMachine.h>
#include <core/animation/crossfade.h>

#include <string_view>
#include <vector>

// Plays a state machine for one entity: the state it is in, and what the game told it. Its states fade, so changing at any moment doesn't jump
class AnimStateMachinePlayer
{
public:
	// Note: Goes to the first state at once, with the parameters as they are in the file. The data is shared, so it has to live as long as it plays
	void Start( const AnimStateMachineData& data );

	// Note: These return false when the state machine doesn't have that name, or it isn't of that type
	bool SetParameter( std::string_view name, float value );
	bool SetParameter( std::string_view name, bool bValue );

	// Note: Only for the next Advance. It is lost when no transition uses it then
	bool SetTrigger( std::string_view name );

	// Note: Null before Start
	const AnimStateMachineData* GetData() const { return m_Data; }

	// Note: In the order of the data. A yes or no is 0 or 1
	float GetParameterValue( u32 parameter ) const { return m_Values[parameter]; }

	// Note: The one it goes to, since the start of the fade. Null before Start
	const AnimState* GetState() const { return m_Data != nullptr ? &m_Data->states[m_State] : nullptr; }

	// Note: The last one taken, or null when there was none
	const AnimTransition* GetLastTransition() const { return m_LastTransition; }

	// Note: The one that only waits for a moment of the step, or null
	const AnimTransition* GetWaitingTransition() const { return m_WaitingTransition; }

	// Note: In m/s, the speed that the pose is made for, also in a fade. The feet only stay in place if the entity goes at this speed, for
	// example while it stops
	float GetGroundSpeed() const { return m_Crossfade.GetPoseBlendValue(); }

	const Crossfade& GetCrossfade() const { return m_Crossfade; }

	// Note: The speeds and the marks are those of the clips in the library, so the same state machine works for models with other steps. Takes at
	// most one transition, the first of the file that is possible, also in the middle of a fade
	void Advance( float deltaTime, const AnimationLibrary& library );

	// Note: Over what the pose already has, like a Crossfade
	void WritePose( const AnimationLibrary& library, AnimPose& pose ) const { m_Crossfade.WritePose( library, pose ); }

private:
	bool SetValue( std::string_view name, AnimParameterType type, float value );

	// Note: Whether the game asks for it now. It may still have to wait for the clip or the step
	bool IsAsked( const AnimTransition& transition ) const;
	bool IsReady( const AnimTransition& transition, const AnimationLibrary& library ) const;

	bool IsTrue( const AnimCondition& condition ) const;

	// Note: One that waits for the end takes at most half of the clip, so a short clip is still seen
	float GetFadeSeconds( const AnimTransition& transition, const AnimationLibrary& library ) const;

	void PlayState( u32 state, float fadeSeconds, const AnimationLibrary& library );

	// Note: The clip whose marks a transition waits for, or null when it can't wait: its clip or the mark aren't in the library
	const AnimationClip* GetMarkedClip( const AnimTransition& transition, const AnimationLibrary& library ) const;

	const AnimStateMachineData* m_Data  = nullptr;
	u32                         m_State = 0;

	const AnimTransition* m_LastTransition    = nullptr;
	const AnimTransition* m_WaitingTransition = nullptr;

	std::vector<float> m_Values;

	// Note: The ones set since the last Advance
	std::vector<u32> m_Triggers;

	Crossfade m_Crossfade;

	// Note: The one of the last Advance. Only compared, to know when it changes
	const AnimationLibrary* m_LastLibrary = nullptr;

	// Note: Of the step, before the last Advance
	float m_LastPhase = 0.0f;
};
