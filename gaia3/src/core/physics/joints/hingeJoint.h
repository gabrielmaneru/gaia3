#pragma once

#include <core/math/mathDefines.h>
#include <core/physics/joints/joint.h>
#include <core/system/types.h>

// Holds a point and an axis of two bodies together, so one only turns around it from the other, like a knee or a door. Its axis
// is the frames' X, across the limb when their Y is along it
class HingeJoint : public Joint
{
public:
	HingeJoint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& place );

	JointType GetType() const override { return JointType::Hinge; }

	// Note: In radians, how far the second can turn, with 0 for how they were joined. From -pi to pi for any way
	float GetLowestAngle() const { return m_LowestAngle; }
	float GetHighestAngle() const { return m_HighestAngle; }
	void  SetRange( float lowest, float highest );

	// Note: Turns the second at a speed, in radians per second, with at most that torque. Without any torque it is off
	float GetMotorSpeed() const { return m_MotorSpeed; }
	float GetMotorTorque() const { return m_MotorTorque; }
	void  SetMotor( float speed, float torque );

	// Note: As the bodies are now
	float GetAngle() const;

protected:
	// Note: Only around its axis, so holding the axes together doesn't use any of it
	float GetTurnFriction() const override { return 0.0f; }
	void  UpdateLimits( const SolverBody& first, const SolverBody& second ) override;

	// Note: Its axis in cyan, and its range
	void Editor_DebugDrawOwn( const RigidTransform& first, const RigidTransform& second ) const override;

private:
	// Note: The place of each in the limits. The last ones hold best, and the axes are the worst to lose
	static constexpr u32 kMotor      = 0;
	static constexpr u32 kFriction   = 1;
	static constexpr u32 kLowAngle   = 2;
	static constexpr u32 kHighAngle  = 3;
	static constexpr u32 kAlignY     = 4;
	static constexpr u32 kAlignZ     = 5;
	static constexpr u32 kLimitCount = 6;

	// Note: As the frames are turned
	float GetAngle( const Quat& firstTurn, const Quat& secondTurn ) const;

	void UpdateMotor( const SolverBody& first, const SolverBody& second );
	void UpdateAlign( const SolverBody& first, const SolverBody& second );

	float m_LowestAngle  = -kPi;
	float m_HighestAngle = kPi;
	float m_MotorSpeed   = 0.0f;
	float m_MotorTorque  = 0.0f;
};
