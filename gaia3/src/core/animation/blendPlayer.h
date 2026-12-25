#pragma once

#include <core/animation/animPose.h>
#include <core/animation/blendSpace.h>
#include <core/model/animationClip.h>

#include <vector>

// Plays the clips of a BlendSpace. Those in step share a phase, so their feet land together, and it advances at the pace where the steps cover
// the ground at the speed of the entity
class BlendPlayer
{
public:
	// Note: Starts from the beginning. Asserts that the points are in order
	void              SetSpace( const BlendSpace& space );
	const BlendSpace& GetSpace() const { return m_Space; }

	// Note: Puts the clips at the moment where the other player has them, so changing the space doesn't change the step
	void ContinueFrom( const BlendPlayer& other );

	// Note: Goes toward the value as fast as the space allows, or shows it at once
	void  SetValue( float value ) { m_WantedValue = value; }
	void  JumpToValue( float value );
	float GetValue() const { return m_Value; }

	// Note: From 0 to 1, where the first foot lands at 0 and the other one half way
	float GetPhase() const { return static_cast<float>( m_Phase ); }
	void  SetPhase( float phase ) { m_Phase = static_cast<double>( phase ); }

	// Note: The one that is seen the most, or null when the space has no points
	const BlendPoint* GetMainPoint() const;

	// Note: How many times the clips in step play in a second at the current value
	double GetStepRate( const AnimationLibrary& library ) const;

	void Advance( float deltaTime, const AnimationLibrary& library );

	// Note: Over what the pose already has. Only the dofs that its clips animate. One that only one of the two mixed has comes from the value that
	// the pose has, or goes toward it. A clip that the library doesn't have doesn't write any, and neither does a space without points
	void WritePose( const AnimationLibrary& library, AnimPose& pose ) const;

private:
	void MoveValue( float deltaTime );

	// Note: Whether both play the same clip at the same moment. Then it is one clip that changes its pace, so there is nothing to blend
	bool IsSameClip( u32 a, u32 b ) const;

	// Note: The first point that plays the same clip, which has the phase of all of them
	u32 FindFirstWithClip( u32 point ) const;

	double GetPointPhase( u32 point ) const;

	// Note: How fast a clip that isn't in step plays at the current value
	float GetOwnSpeed( u32 point ) const;

	// Note: How long the clip takes at its value, or 0 when it isn't in step
	double GetStepLength( u32 point, const AnimationLibrary& library ) const;

	void WritePointPose( u32 point, const AnimationLibrary& library, AnimPose& pose ) const;

	BlendSpace m_Space;
	float      m_Value       = 0.0f;
	float      m_WantedValue = 0.0f;
	double     m_Phase       = 0.0;

	// Note: From 0 to 1, for the clips that aren't in step
	std::vector<double> m_OwnPhases;
};
