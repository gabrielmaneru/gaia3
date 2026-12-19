#include "rigidBody.h"

#include <core/log.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>

#include <math.h>

namespace
{
Quat Turn( const Quat& orientation, const Vec3& angularVelocity, float time )
{
	return Normalize( GetQuatFromRotationVector( angularVelocity * Scalar( time ) ) * orientation );
}
} // namespace

bool CanPush( const RigidBody* body )
{
	return body != nullptr && body->GetType() == BodyType::Dynamic && !body->IsAsleep();
}

void RigidBody::SetType( BodyType type )
{
	// Note: A Kinematic body can be turning around a locked axis
	m_Type = type;
	SetAngularVelocity( m_AngularVelocity );
	WakeUp();
}

void RigidBody::WakeUp()
{
	m_StillTime = 0.0f;
	m_bAsleep   = false;
}

void RigidBody::SetCanSleep( bool bCanSleep )
{
	m_bCanSleep = bCanSleep;
	WakeUp();
}

bool RigidBody::IsAtRest() const
{
	// Note: Longer than anything thrown up or swinging stays at its highest point
	constexpr float kTimeToRest = 0.5f;
	return m_Type == BodyType::Static || m_StillTime >= kTimeToRest;
}

void RigidBody::FallAsleep()
{
	m_bAsleep         = true;
	m_LinearVelocity  = Vec3::V_Zero;
	m_AngularVelocity = Vec3::V_Zero;
}

void RigidBody::Place( const RigidTransform& pose )
{
	WakeUp();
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

void RigidBody::StartAs( const RigidBody& other )
{
	*this = other;
	ClearForces();
	WakeUp();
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
	WakeUp();
}

// Note: The same one again doesn't wake it, so it can be set every frame
void RigidBody::SetLinearVelocity( const Vec3& velocity )
{
	if( velocity != m_LinearVelocity )
	{
		m_LinearVelocity = velocity;
		WakeUp();
	}
}

void RigidBody::SetAngularVelocity( const Vec3& velocity )
{
	const Vec3 allowed = HasLockedRotation() ? RemoveLocked( velocity ) : velocity;
	if( allowed != m_AngularVelocity )
	{
		m_AngularVelocity = allowed;
		WakeUp();
	}
}

Vec3 RigidBody::GetVelocityAt( const Vec3& point ) const
{
	return m_LinearVelocity + Cross( m_AngularVelocity, point - GetCentroid() );
}

void RigidBody::SetLockedRotation( bool bX, bool bY, bool bZ )
{
	m_bLockedX = bX;
	m_bLockedY = bY;
	m_bLockedZ = bZ;
	SetAngularVelocity( m_AngularVelocity );
	WakeUp();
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
	WakeUp();
}

float RigidBody::GetInverseMass() const
{
	return m_Type == BodyType::Dynamic ? 1.0f / m_Mass : 0.0f;
}

Vec3 RigidBody::ApplyInverseInertia( const Vec3& angularMomentum ) const
{
	if( m_Type != BodyType::Dynamic )
		return Vec3::V_Zero;
	if( HasLockedRotation() )
		return ApplyLockedInverseInertia( angularMomentum );

	const Quat axes  = GetInertiaAxes();
	const Vec3 local = axes.Inverse().Rotate( angularMomentum );
	return axes.Rotate( Vec3( local.x / m_Inertia.x, local.y / m_Inertia.y, local.z / m_Inertia.z ) );
}

Vec3 RigidBody::RemoveLocked( const Vec3& vector ) const
{
	if( m_Type != BodyType::Dynamic )
		return vector;

	return Vec3( m_bLockedX ? 0.0f : vector.x, m_bLockedY ? 0.0f : vector.y, m_bLockedZ ? 0.0f : vector.z );
}

Vec3 RigidBody::ApplyLockedInverseInertia( const Vec3& angularMomentum ) const
{
	// Note: The inertia around the axes of the world, a symmetric matrix by its columns
	const Quat axes = GetInertiaAxes();
	Vec3       columns[3];
	for( u32 i = 0; i < 3; ++i )
	{
		Vec3 axis  = Vec3::V_Zero;
		axis[i]    = 1.0f;
		columns[i] = axes.Rotate( axes.Inverse().Rotate( axis ) * m_Inertia );
	}

	// Note: Only the rows and columns of the free axes count, so a locked one turns nothing, whatever the others do. Its own
	// inertia is any that isn't 0
	const float largest    = Max( Max( m_Inertia.x, m_Inertia.y ), m_Inertia.z );
	const bool  bLocked[3] = { m_bLockedX, m_bLockedY, m_bLockedZ };
	for( u32 i = 0; i < 3; ++i )
	{
		for( u32 j = 0; j < 3; ++j )
		{
			if( bLocked[i] || bLocked[j] )
			{
				columns[i][j] = i == j ? largest : 0.0f;
			}
		}
	}

	// Note: Cramer's rule
	const Vec3  momentum    = RemoveLocked( angularMomentum );
	const Vec3  cross       = Cross( columns[1], columns[2] );
	const float determinant = columns[0].Dot( cross );
	return Vec3( momentum.Dot( cross ), momentum.Dot( Cross( columns[2], columns[0] ) ), momentum.Dot( Cross( columns[0], columns[1] ) ) ) / Scalar( determinant );
}

void RigidBody::AddForce( const Vec3& force )
{
	if( force != Vec3::V_Zero )
	{
		m_Force += force;
		WakeUp();
	}
}

void RigidBody::AddTorque( const Vec3& torque )
{
	if( torque != Vec3::V_Zero )
	{
		m_Torque += torque;
		WakeUp();
	}
}

void RigidBody::AddForceAt( const Vec3& force, const Vec3& point )
{
	AddForce( force );
	AddTorque( Cross( point - GetCentroid(), force ) );
}

void RigidBody::ApplyImpulse( const Vec3& impulse )
{
	SetLinearVelocity( m_LinearVelocity + impulse * Scalar( GetInverseMass() ) );
}

void RigidBody::ApplyImpulseAt( const Vec3& impulse, const Vec3& point )
{
	ApplyImpulse( impulse );
	SetAngularVelocity( m_AngularVelocity + ApplyInverseInertia( Cross( point - GetCentroid(), impulse ) ) );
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
	if( m_Type != BodyType::Dynamic || m_bAsleep )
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

	// Note: Without rounding, so a locked body never leans
	if( HasLockedRotation() && m_AngularVelocity == Vec3::V_Zero )
		return;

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

void RigidBody::UpdateStillTime( float stepTime )
{
	constexpr float kStillSpeed = 0.05f;

	// Note: A slow Kinematic one is slow on purpose
	const float speed  = GetOverallSpeed();
	const bool  bStill = m_Type == BodyType::Dynamic ? speed < kStillSpeed : speed == 0.0f;
	m_StillTime        = bStill && m_bCanSleep ? m_StillTime + stepTime : 0.0f;
}

// Note: How fast it would move without turning, with the same energy
float RigidBody::GetOverallSpeed() const
{
	const Vec3  turning  = GetInertiaAxes().Inverse().Rotate( m_AngularVelocity );
	const float turnedSq = Dot( turning * turning, m_Inertia ) / m_Mass;
	return sqrtf( m_LinearVelocity.LengthSq() + turnedSq );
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
