#include "hingeJoint.h"

#include <core/editor/debugDraw.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <math.h>

HingeJoint::HingeJoint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& place )
    : Joint( first, firstBody, second, secondBody, place )
{
	m_Limits.resize( kLimitCount );
	m_Limits[kMotor].bMotor          = true;
	m_Limits[kFriction].bMotor       = true;
	m_Limits[kLowAngle].bOnlyPushes  = true;
	m_Limits[kHighAngle].bOnlyPushes = true;
}

void HingeJoint::SetRange( float lowest, float highest )
{
	GAIA_ASSERT( lowest <= highest );
	Change( m_LowestAngle, lowest );
	Change( m_HighestAngle, highest );
}

void HingeJoint::SetMotor( float speed, float torque )
{
	GAIA_ASSERT( torque >= 0.0f );
	Change( m_MotorSpeed, speed );
	Change( m_MotorTorque, torque );
}

float HingeJoint::GetAngle() const
{
	return GetAngle( GetFirstWorldFrame().rotation, GetSecondWorldFrame().rotation );
}

void HingeJoint::UpdateLimits( const SolverBody& first, const SolverBody& second )
{
	const Vec3 axis = GetFirstTurn( first ).Rotate( Vec3::V_Right );
	UpdateMotor( first, second );
	UpdateRange( m_Limits[kLowAngle], m_Limits[kHighAngle], first, second, axis, GetAngle( GetFirstTurn( first ), GetSecondTurn( second ) ), m_LowestAngle, m_HighestAngle );
	UpdateAlign( first, second );
}

void HingeJoint::Editor_DebugDrawOwn( const RigidTransform& first, const RigidTransform& second ) const
{
	constexpr float kAxisLength  = 0.1f;
	constexpr float kRangeLength = 0.2f;

	const Vec3 along = Vec3::V_Right * Scalar( kAxisLength );
	debugDraw::DrawLine( TransformPoint( first, -along ), TransformPoint( first, along ), Color::V_Cyan, false );
	Editor_DebugDrawRange( second, Vec3::V_Right, Vec3::V_Down * Scalar( kRangeLength ), GetAngle(), m_LowestAngle, m_HighestAngle );
}

float HingeJoint::GetAngle( const Quat& firstTurn, const Quat& secondTurn ) const
{
	return GetTurnAround( firstTurn, secondTurn, Vec3::V_Right, m_LowestAngle, m_HighestAngle );
}

void HingeJoint::UpdateMotor( const SolverBody& first, const SolverBody& second )
{
	const Vec3 axis = GetFirstTurn( first ).Rotate( Vec3::V_Right );

	JointLimit& motor = m_Limits[kMotor];
	motor.axis        = ConstraintAxis::MakeTurn( first, second, axis );
	motor.speed       = m_MotorSpeed;
	motor.maxForce    = m_MotorTorque;

	// Note: Friction is a motor whose speed is 0
	JointLimit& friction = m_Limits[kFriction];
	friction.axis        = motor.axis;
	friction.maxForce    = GetFriction();
}

void HingeJoint::UpdateAlign( const SolverBody& first, const SolverBody& second )
{
	const Quat rotation   = GetFirstTurn( first );
	const Vec3 firstAxis  = rotation.Rotate( Vec3::V_Right );
	const Vec3 secondAxis = GetSecondTurn( second ).Rotate( Vec3::V_Right );
	const Vec3 acrossY    = rotation.Rotate( Vec3::V_Up );
	const Vec3 acrossZ    = rotation.Rotate( Vec3::V_Back );

	// Note: The turn that takes the second's axis back to the first's. It also works when they are opposite
	const Vec3  cross = Cross( secondAxis, firstAxis );
	const float angle = atan2f( cross.Length(), firstAxis.Dot( secondAxis ) );
	const Vec3  back  = NormalizeSafe( cross, acrossY ) * Scalar( angle );

	m_Limits[kAlignY].axis     = ConstraintAxis::MakeTurn( first, second, acrossY );
	m_Limits[kAlignY].distance = back.Dot( acrossY );
	m_Limits[kAlignZ].axis     = ConstraintAxis::MakeTurn( first, second, acrossZ );
	m_Limits[kAlignZ].distance = back.Dot( acrossZ );
}
