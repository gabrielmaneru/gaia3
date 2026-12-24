#pragma once

#include <core/math/mathDefines.h>
#include <core/physics/joints/joint.h>
#include <core/system/types.h>

// Holds a point and an axis of two bodies together, so they only turn around that axis, like a knee or a door. The axis is the X of its
// frames, across the limb when Y goes along it
class HingeJoint : public Joint
{
public:
	HingeJoint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& place );

	JointType GetType() const override { return JointType::Hinge; }

	// Note: In radians, how far the second can turn. It is 0 as they were joined, and from -pi to pi has no limit
	float GetLowestAngle() const { return m_LowestAngle; }
	float GetHighestAngle() const { return m_HighestAngle; }
	void  SetRange( float lowest, float highest );

	// Note: The speed the motor turns the second at, in radians per second, and the most torque it uses. With no torque it is off
	float GetMotorSpeed() const { return m_MotorSpeed; }
	float GetMotorTorque() const { return m_MotorTorque; }
	void  SetMotor( float speed, float torque );

	// Note: Measured now, in radians
	float GetAngle() const;

protected:
	// Note: The friction is only around the axis, and has its own limit
	float GetTurnFriction() const override { return 0.0f; }
	void  UpdateLimits( const SolverBody& first, const SolverBody& second ) override;

	// Note: The axis in cyan, and the range of angles
	void Editor_DebugDrawOwn( const RigidTransform& first, const RigidTransform& second ) const override;

private:
	// Note: The index of each limit. The last ones are solved last and hold best, so they are the axes
	static constexpr u32 kMotor      = 0;
	static constexpr u32 kFriction   = 1;
	static constexpr u32 kLowAngle   = 2;
	static constexpr u32 kHighAngle  = 3;
	static constexpr u32 kAlignY     = 4;
	static constexpr u32 kAlignZ     = 5;
	static constexpr u32 kLimitCount = 6;

	// Note: From the rotation of each frame
	float GetAngle( const Quat& firstTurn, const Quat& secondTurn ) const;

	void UpdateMotor( const SolverBody& first, const SolverBody& second );
	void UpdateAlign( const SolverBody& first, const SolverBody& second );

	float m_LowestAngle  = -kPi;
	float m_HighestAngle = kPi;
	float m_MotorSpeed   = 0.0f;
	float m_MotorTorque  = 0.0f;
};
