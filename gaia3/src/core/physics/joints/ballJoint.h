#pragma once

#include <core/math/mathDefines.h>
#include <core/physics/joints/joint.h>
#include <core/system/types.h>

// Holds a point of two bodies together and lets them turn around it, like a shoulder or the links of a chain. Its axis is the
// frames' Y, along the limb. Turn the first frame for a cone that isn't centered on how they were joined
class BallJoint : public Joint
{
public:
	BallJoint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& place );

	JointType GetType() const override { return JointType::Ball; }

	// Note: In radians, how far the second's axis can lean from the first's. Pi for any way
	float GetCone() const { return m_Cone; }
	void  SetCone( float angle );

	// Note: In radians, how far the second can turn around its axis, with 0 for the first's way. From -pi to pi for any way
	float GetLowestTwist() const { return m_LowestTwist; }
	float GetHighestTwist() const { return m_HighestTwist; }
	void  SetTwist( float lowest, float highest );

	// Note: As the bodies are now
	float GetLean() const;
	float GetTwist() const;

protected:
	void UpdateLimits( const SolverBody& first, const SolverBody& second ) override;

	// Note: Its cone in cyan with the second's axis in yellow, and its range of twists
	void Editor_DebugDrawOwn( const RigidTransform& first, const RigidTransform& second ) const override;

private:
	// Note: The place of each in the limits
	static constexpr u32 kCone       = 0;
	static constexpr u32 kLowTwist   = 1;
	static constexpr u32 kHighTwist  = 2;
	static constexpr u32 kLimitCount = 3;

	// Note: As the frames are turned
	static float GetLean( const Quat& firstTurn, const Quat& secondTurn );
	float        GetTwist( const Quat& firstTurn, const Quat& secondTurn ) const;

	void UpdateCone( const SolverBody& first, const SolverBody& second );
	void UpdateTwist( const SolverBody& first, const SolverBody& second );

	float m_Cone         = kPi;
	float m_LowestTwist  = -kPi;
	float m_HighestTwist = kPi;
};
