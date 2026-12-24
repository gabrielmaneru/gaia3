#pragma once

#include <core/animation/blendSpace.h>
#include <core/model/animationClip.h>
#include <core/model/skeletonData.h>

#include <vector>

// Plays the clips of a BlendSpace. Those in step share a phase, so their feet land together, and it advances at the pace where the steps cover
// the ground at the speed of the entity
class BlendPlayer
{
public:
	// Note: Starts from the beginning. Asserts that the points are in order
	void              SetSpace( const BlendSpace& space );
	const BlendSpace& GetSpace() const { return m_Space; }

	// Note: Goes toward the value as fast as the space allows, or shows it at once
	void  SetValue( float value ) { m_WantedValue = value; }
	void  JumpToValue( float value );
	float GetValue() const { return m_Value; }

	// Note: From 0 to 1, where the first foot lands at 0 and the other one half way
	float GetPhase() const { return static_cast<float>( m_Phase ); }

	void Advance( float deltaTime, const AnimationLibrary& library );

	// Note: A clip that the library doesn't have gives the rest pose, and so does a space without points
	void GetPose( const AnimationLibrary& library, const SkeletonData& skeletonData, SkeletonPose& outPose ) const;

private:
	void MoveValue( float deltaTime );

	// Note: How long the clip takes at its value, or 0 when it isn't in step
	double GetStepLength( u32 point, const AnimationLibrary& library ) const;

	// Note: How many times the clips in step play in a second at the current value
	double GetStepRate( const AnimationLibrary& library ) const;

	void GetPointPose( u32 point, const AnimationLibrary& library, const SkeletonData& skeletonData, SkeletonPose& outPose ) const;

	BlendSpace m_Space;
	float      m_Value       = 0.0f;
	float      m_WantedValue = 0.0f;
	double     m_Phase       = 0.0;

	// Note: In seconds, for each point that isn't in step
	std::vector<double> m_Times;
};
