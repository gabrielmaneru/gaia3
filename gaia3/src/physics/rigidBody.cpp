#include "rigidBody.h"

#include <core/log.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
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

		const Vec3 centroid    = GetCentroidAt( placed ) + ( GetCentroidAt( moved ) - GetCentroidAt( m_InterpolatedPose ) );
		const Quat orientation = Normalize( moved.rotation * m_InterpolatedPose.rotation.Inverse() * placed.rotation );
		moved                  = GetPoseAround( centroid, orientation );
	}
	m_InterpolatedPose = placed;
	UpdateMassPose();
}

void RigidBody::MovePose( const RigidTransform& offset )
{
	for( RigidTransform* pose : { &m_Pose, &m_PrevPose, &m_InterpolatedPose } )
	{
		*pose          = *pose * offset;
		pose->rotation = NormalizeSafe( pose->rotation );
	}
	m_LinearVelocity = GetVelocityAt( GetCentroidAt( m_Pose ) );
	UpdateMassPose();
}

Vec3 RigidBody::GetVelocityAt( const Vec3& point ) const
{
	return m_LinearVelocity + Cross( m_AngularVelocity, point - GetCentroid() );
}

void RigidBody::SetMassProperties( float mass, const MassProperties& properties )
{
	GAIA_ASSERT( mass > 0.0f );
	GAIA_ASSERT( properties.inertia.x > 0.0f && properties.inertia.y > 0.0f && properties.inertia.z > 0.0f );
	m_LinearVelocity = GetVelocityAt( m_Pose.position + m_Pose.rotation.Rotate( properties.centroid ) );
	m_Mass           = mass;
	m_Centroid       = properties.centroid;
	m_Inertia        = properties.inertia * Scalar( mass );
	m_InertiaAxes    = properties.axes;
	UpdateMassPose();
}

float RigidBody::GetInverseMass() const
{
	return m_Type == BodyType::Dynamic ? 1.0f / m_Mass : 0.0f;
}

Vec3 RigidBody::ApplyInverseInertia( const Vec3& angularMomentum ) const
{
	if( m_Type != BodyType::Dynamic )
		return Vec3::V_Zero;

	const Quat axes  = GetInertiaAxes();
	const Vec3 local = axes.Inverse().Rotate( angularMomentum );
	return axes.Rotate( Vec3( local.x / m_Inertia.x, local.y / m_Inertia.y, local.z / m_Inertia.z ) );
}

void RigidBody::AddForceAt( const Vec3& force, const Vec3& point )
{
	AddForce( force );
	AddTorque( Cross( point - GetCentroid(), force ) );
}

void RigidBody::ApplyImpulse( const Vec3& impulse )
{
	m_LinearVelocity += impulse * Scalar( GetInverseMass() );
}

void RigidBody::ApplyImpulseAt( const Vec3& impulse, const Vec3& point )
{
	ApplyImpulse( impulse );
	m_AngularVelocity += ApplyInverseInertia( Cross( point - GetCentroid(), impulse ) );
}

void RigidBody::SetOrientation( const Quat& orientation )
{
	m_Pose.rotation     = orientation;
	m_MassPose.rotation = orientation * m_InertiaAxes;
}

void RigidBody::UpdateMassPose()
{
	m_MassPose = RigidTransform( GetCentroidAt( m_Pose ), m_Pose.rotation * m_InertiaAxes );
}

Vec3 RigidBody::GetCentroidAt( const RigidTransform& pose ) const
{
	return pose.position + pose.rotation.Rotate( m_Centroid );
}

RigidTransform RigidBody::GetPoseAround( const Vec3& centroid, const Quat& orientation ) const
{
	return RigidTransform( centroid - orientation.Rotate( m_Centroid ), orientation );
}

void RigidBody::StartSimulating()
{
	if( !m_bSimulated && m_Type != BodyType::Static )
	{
		m_bSimulated = true;
		OnFirstStep();
	}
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

	m_MassPose.position += m_LinearVelocity * Scalar( stepTime );
	UpdateOrientation( stepTime );
	m_Pose = GetPoseAround( m_MassPose.position, m_Pose.rotation );
}

void RigidBody::UpdateOrientation( float stepTime )
{
	const Quat startOrientation = m_Pose.rotation;
	if( m_Type == BodyType::Kinematic )
	{
		SetOrientation( Turn( startOrientation, m_AngularVelocity, stepTime ) );
		return;
	}

	// Note: A body left alone keeps its angular momentum, so its velocity changes as its axes turn, like a thrown racket
	const Quat startAxes       = GetInertiaAxes();
	const Vec3 localMomentum   = startAxes.Inverse().Rotate( m_AngularVelocity ) * m_Inertia;
	const Vec3 angularMomentum = startAxes.Rotate( localMomentum );

	// Note: Halfway only to know the velocity there, as the one from the start makes it spin ever faster
	SetOrientation( Turn( startOrientation, m_AngularVelocity, stepTime * 0.5f ) );
	const Vec3 halfVelocity = ApplyInverseInertia( angularMomentum );

	// Note: The whole step, from the start again
	SetOrientation( Turn( startOrientation, halfVelocity, stepTime ) );
	m_AngularVelocity = ApplyInverseInertia( angularMomentum );
}

void RigidBody::UpdateInterpolatedPose( float stepFraction )
{
	// Note: A body at rest stays exactly where it is, without rounding
	RigidTransform pose = m_Pose;
	if( m_PrevPose != m_Pose )
	{
		const Vec3 centroid = Lerp( GetCentroidAt( m_PrevPose ), GetCentroidAt( m_Pose ), stepFraction );
		pose                = GetPoseAround( centroid, Lerp( m_PrevPose, m_Pose, stepFraction ).rotation );
	}

	if( pose != m_InterpolatedPose )
	{
		m_InterpolatedPose = pose;
		OnInterpolatedPoseChanged();
	}
}
