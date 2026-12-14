#include "rigidBody.h"

#include <core/log.h>
#include <math/conversions.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>

namespace
{
Quat Turn( const Quat& orientation, const Vec3& angularVelocity, float time )
{
	return Normalize( GetQuatFromRotationVector( angularVelocity * Scalar( time ) ) * orientation );
}
} // namespace

void RigidBody::Place( const RigidTransform& pose )
{
	const RigidTransform placed( pose.position, NormalizeSafe( pose.rotation ) );
	RigidTransform*      poses[2] = { &m_Pose, &m_PrevPose };
	for( u32 i = 0; i < 2; ++i )
	{
		// Note: A body that isn't ahead goes exactly there, without rounding
		RigidTransform& moved = *poses[i];
		if( moved == m_InterpolatedPose )
		{
			moved = placed;
			continue;
		}

		moved.position = placed.position + ( moved.position - m_InterpolatedPose.position );
		moved.rotation = Normalize( moved.rotation * m_InterpolatedPose.rotation.Inverse() * placed.rotation );
	}
	m_InterpolatedPose = placed;
}

Vec3 RigidBody::GetVelocityAt( const Vec3& point ) const
{
	return m_LinearVelocity + Cross( m_AngularVelocity, point - m_Pose.position );
}

void RigidBody::SetMassAndInertia( float mass, const Vec3& inertia )
{
	GAIA_ASSERT( mass > 0.0f );
	GAIA_ASSERT( inertia.x > 0.0f && inertia.y > 0.0f && inertia.z > 0.0f );
	m_Mass    = mass;
	m_Inertia = inertia;
}

float RigidBody::GetInverseMass() const
{
	return m_Type == BodyType::Dynamic ? 1.0f / m_Mass : 0.0f;
}

Vec3 RigidBody::ApplyInverseInertia( const Vec3& angularMomentum ) const
{
	if( m_Type != BodyType::Dynamic )
		return Vec3::V_Zero;

	const Vec3 local = m_Pose.rotation.Inverse().Rotate( angularMomentum );
	return m_Pose.rotation.Rotate( Vec3( local.x / m_Inertia.x, local.y / m_Inertia.y, local.z / m_Inertia.z ) );
}

void RigidBody::AddForceAt( const Vec3& force, const Vec3& point )
{
	AddForce( force );
	AddTorque( Cross( point - m_Pose.position, force ) );
}

void RigidBody::ApplyImpulse( const Vec3& impulse )
{
	m_LinearVelocity += impulse * Scalar( GetInverseMass() );
}

void RigidBody::ApplyImpulseAt( const Vec3& impulse, const Vec3& point )
{
	ApplyImpulse( impulse );
	m_AngularVelocity += ApplyInverseInertia( Cross( point - m_Pose.position, impulse ) );
}

void RigidBody::GatherForces( float deltaTime )
{
	m_GatheredForce += m_Force * Scalar( deltaTime );
	m_GatheredTorque += m_Torque * Scalar( deltaTime );
	m_Force  = Vec3::V_Zero;
	m_Torque = Vec3::V_Zero;
}

void RigidBody::AverageForces( float gatheredTime )
{
	m_Force  = m_GatheredForce / Scalar( gatheredTime );
	m_Torque = m_GatheredTorque / Scalar( gatheredTime );
}

void RigidBody::ClearForces()
{
	m_Force          = Vec3::V_Zero;
	m_Torque         = Vec3::V_Zero;
	m_GatheredForce  = Vec3::V_Zero;
	m_GatheredTorque = Vec3::V_Zero;
}

void RigidBody::UpdateVelocity( const Vec3& gravity, float stepTime )
{
	if( m_Type != BodyType::Dynamic )
		return;

	m_LinearVelocity += ( gravity + m_Force * Scalar( GetInverseMass() ) ) * Scalar( stepTime );
	m_AngularVelocity += ApplyInverseInertia( m_Torque * Scalar( stepTime ) );
}

void RigidBody::UpdatePose( float stepTime )
{
	if( m_Type == BodyType::Static || ( m_LinearVelocity == Vec3::V_Zero && m_AngularVelocity == Vec3::V_Zero ) )
		return;

	m_Pose.position += m_LinearVelocity * Scalar( stepTime );

	const Quat startOrientation = m_Pose.rotation;
	if( m_Type == BodyType::Kinematic )
	{
		m_Pose.rotation = Turn( startOrientation, m_AngularVelocity, stepTime );
		return;
	}

	// Note: A body left alone keeps its angular momentum, so its velocity changes as its axes turn, like a thrown racket
	const Vec3 localMomentum   = startOrientation.Inverse().Rotate( m_AngularVelocity ) * m_Inertia;
	const Vec3 angularMomentum = startOrientation.Rotate( localMomentum );

	// Note: Halfway only to know the velocity there, as the one from the start makes it spin ever faster
	m_Pose.rotation         = Turn( startOrientation, m_AngularVelocity, stepTime * 0.5f );
	const Vec3 halfVelocity = ApplyInverseInertia( angularMomentum );

	// Note: The whole step, from the start again
	m_Pose.rotation   = Turn( startOrientation, halfVelocity, stepTime );
	m_AngularVelocity = ApplyInverseInertia( angularMomentum );
}

void RigidBody::UpdateInterpolatedPose( float stepFraction )
{
	// Note: A body at rest stays exactly where it is, without rounding
	const RigidTransform pose = m_PrevPose == m_Pose ? m_Pose : Lerp( m_PrevPose, m_Pose, stepFraction );
	if( pose != m_InterpolatedPose )
	{
		m_InterpolatedPose = pose;
		OnInterpolatedPoseChanged();
	}
}
