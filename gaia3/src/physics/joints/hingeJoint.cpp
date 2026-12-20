#include "hingeJoint.h"

#include <core/log.h>
#include <math/vectorTransforms.h>

#include <math.h>

HingeJoint::HingeJoint( RigidBody* first, RigidBody* second, const RigidTransform& place )
    : Joint( first, second, place )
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
	return GetTurnAround( Vec3::V_Right, m_LowestAngle, m_HighestAngle );
}

void HingeJoint::UpdateLimits( const RigidBody& first, const RigidBody& second )
{
	const Vec3 axis = GetFirstWorldFrame().rotation.Rotate( Vec3::V_Right );
	UpdateMotor( first, second );
	UpdateRange( m_Limits[kLowAngle], m_Limits[kHighAngle], first, second, axis, GetAngle(), m_LowestAngle, m_HighestAngle );
	UpdateAlign( first, second );
}

void HingeJoint::UpdateMotor( const RigidBody& first, const RigidBody& second )
{
	const Vec3 axis = GetFirstWorldFrame().rotation.Rotate( Vec3::V_Right );

	JointLimit& motor = m_Limits[kMotor];
	motor.axis        = ConstraintAxis::MakeTurn( first, second, axis );
	motor.speed       = m_MotorSpeed;
	motor.maxForce    = m_MotorTorque;

	// Note: A motor that stays still
	JointLimit& friction = m_Limits[kFriction];
	friction.axis        = motor.axis;
	friction.maxForce    = GetFriction();
}

void HingeJoint::UpdateAlign( const RigidBody& first, const RigidBody& second )
{
	const Quat rotation   = GetFirstWorldFrame().rotation;
	const Vec3 firstAxis  = rotation.Rotate( Vec3::V_Right );
	const Vec3 secondAxis = GetSecondWorldFrame().rotation.Rotate( Vec3::V_Right );
	const Vec3 acrossY    = rotation.Rotate( Vec3::V_Up );
	const Vec3 acrossZ    = rotation.Rotate( Vec3::V_Back );

	// Note: The turn that brings the second's axis back to the first's, also when it is the opposite way
	const Vec3  cross = Cross( secondAxis, firstAxis );
	const float angle = atan2f( cross.Length(), firstAxis.Dot( secondAxis ) );
	const Vec3  back  = NormalizeSafe( cross, acrossY ) * Scalar( angle );

	m_Limits[kAlignY].axis     = ConstraintAxis::MakeTurn( first, second, acrossY );
	m_Limits[kAlignY].distance = back.Dot( acrossY );
	m_Limits[kAlignZ].axis     = ConstraintAxis::MakeTurn( first, second, acrossZ );
	m_Limits[kAlignZ].distance = back.Dot( acrossZ );
}
