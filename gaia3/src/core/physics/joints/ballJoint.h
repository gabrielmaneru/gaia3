#pragma once

#include <core/math/mathDefines.h>
#include <core/physics/joints/joint.h>
#include <core/system/types.h>

// Holds a point of two bodies together and lets them turn around it, like a shoulder or the links of a chain. Its axis is the Y of its
// frames, along the limb. Turn the first frame to center the cone away from how they were joined
class BallJoint : public Joint
{
public:
	BallJoint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& place );

	JointType GetType() const override { return JointType::Ball; }

	// Note: In radians, how far the second's axis can lean from the first's. Pi has no limit
	float GetCone() const { return m_Cone; }
	void  SetCone( float angle );

	// Note: In radians, how far the second can turn around its axis. It is 0 as they were joined, and from -pi to pi has no limit
	float GetLowestTwist() const { return m_LowestTwist; }
	float GetHighestTwist() const { return m_HighestTwist; }
	void  SetTwist( float lowest, float highest );

	// Note: Measured now, in radians
	float GetLean() const;
	float GetTwist() const;

protected:
	void UpdateLimits( const SolverBody& first, const SolverBody& second ) override;

	// Note: The cone in cyan, the second's axis in yellow and the range of twists
	void Editor_DebugDrawOwn( const RigidTransform& first, const RigidTransform& second ) const override;

private:
	// Note: The index of each limit
	static constexpr u32 kCone       = 0;
	static constexpr u32 kLowTwist   = 1;
	static constexpr u32 kHighTwist  = 2;
	static constexpr u32 kLimitCount = 3;

	// Note: From the rotation of each frame
	static float GetLean( const Quat& firstTurn, const Quat& secondTurn );
	float        GetTwist( const Quat& firstTurn, const Quat& secondTurn ) const;

	void UpdateCone( const SolverBody& first, const SolverBody& second );
	void UpdateTwist( const SolverBody& first, const SolverBody& second );

	float m_Cone         = kPi;
	float m_LowestTwist  = -kPi;
	float m_HighestTwist = kPi;
};
