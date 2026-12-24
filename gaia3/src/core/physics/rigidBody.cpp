#include "rigidBody.h"

#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/physicsActor.h>
#include <core/physics/solver/solverBody.h>
#include <core/system/log.h>

#include <math.h>

RigidBody::RigidBody( PhysicsActor& actor, u32 index )
    : m_Actor( &actor ), m_Index( index )
{
}

Vec3 RigidBody::GetLocalCentroid() const
{
	return TransformPoint( m_LocalPose, m_Mass.centroid );
}

void RigidBody::StartAs( const RigidBody& other )
{
	const u32 index = m_Index;
	*this           = other;
	m_Index         = index;
	ClearForces();
}

void RigidBody::SetMassProperties( float mass, const MassProperties& properties )
{
	GAIA_ASSERT( mass > 0.0f );
	GAIA_ASSERT( properties.inertia.x > 0.0f && properties.inertia.y > 0.0f && properties.inertia.z > 0.0f );
	m_LinearVelocity += Cross( m_AngularVelocity, properties.centroid - m_Mass.centroid );
	m_Mass.mass        = mass;
	m_Mass.centroid    = properties.centroid;
	m_Mass.inertia     = properties.inertia * Scalar( mass );
	m_Mass.inertiaAxes = properties.axes;
}

void RigidBody::MoveLocalPose( const RigidTransform& pose )
{
	const RigidTransform offset = UnTransform( m_LocalPose, pose );
	const Quat           toNew  = offset.rotation.Inverse();
	m_LinearVelocity            = toNew.Rotate( m_LinearVelocity + Cross( m_AngularVelocity, TransformPoint( offset, m_Mass.centroid ) - m_Mass.centroid ) );
	m_AngularVelocity           = toNew.Rotate( m_AngularVelocity );
	m_LocalPose                 = pose;
	m_PrevLocalPose             = pose;
	m_InterpolatedLocalPose     = pose;
}

void RigidBody::TurnVelocity( const Quat& previous, const Quat& orientation )
{
	if( orientation != previous )
	{
		const Quat turn   = orientation.Inverse() * previous;
		m_LinearVelocity  = turn.Rotate( m_LinearVelocity );
		m_AngularVelocity = turn.Rotate( m_AngularVelocity );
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
	// Note: With more steps than frames, a step can start right after another, without new forces
	if( gatheredTime <= 0.0f )
		return;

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

void RigidBody::UpdateReach( const Vec3& gravity, float stepTime )
{
	m_Reach = 0.0f;
	if( m_Mass.type != BodyType::Static && !IsAsleep() )
	{
		m_Reach = ( m_LinearVelocity.Length() + gravity.Length() * stepTime + m_AngularVelocity.Length() * m_Radius ) * stepTime;
	}
}

SolverBody RigidBody::MakeSolverBody( const RigidTransform& pose ) const
{
	SolverBody body( m_Mass, pose );
	if( GetType() != BodyType::Static )
	{
		body.SetVelocity( pose.rotation.Rotate( m_LinearVelocity ), m_Mass.RemoveLocked( pose.rotation.Rotate( m_AngularVelocity ) ) );
		body.SetForces( m_Force, m_Torque );
	}
	return body;
}

void RigidBody::TakeVelocityFromSolver( const SolverBody& solved, const Quat& previousOrientation )
{
	// Note: A body that didn't turn stays exactly the same, without rounding
	const Quat& orientation = solved.GetOrientation();
	const bool  bTurned     = orientation != previousOrientation;
	if( bTurned || solved.GetLinearVelocity() != previousOrientation.Rotate( m_LinearVelocity ) )
	{
		m_LinearVelocity = orientation.Inverse().Rotate( solved.GetLinearVelocity() );
	}
	if( bTurned || solved.GetAngularVelocity() != m_Mass.RemoveLocked( previousOrientation.Rotate( m_AngularVelocity ) ) )
	{
		m_AngularVelocity = orientation.Inverse().Rotate( solved.GetAngularVelocity() );
	}
}

bool RigidBody::IsAtRest() const
{
	// Note: Longer than something thrown up or swinging stays still at its highest point
	constexpr float kTimeToRest = 0.5f;
	return m_Mass.type == BodyType::Static || m_StillTime >= kTimeToRest;
}

void RigidBody::FallAsleep()
{
	m_bAsleep         = true;
	m_LinearVelocity  = Vec3::V_Zero;
	m_AngularVelocity = Vec3::V_Zero;
}

void RigidBody::UpdateStillTime( float stepTime )
{
	constexpr float kStillSpeed = 0.05f;

	// Note: A Kinematic body only rests when it doesn't move at all, as a slow one is slow on purpose
	const float speed  = GetOverallSpeed();
	const bool  bStill = m_Mass.type == BodyType::Dynamic ? speed < kStillSpeed : speed == 0.0f;
	m_StillTime        = bStill && m_bCanSleep ? m_StillTime + stepTime : 0.0f;
}

// Note: The speed that would have the same energy without turning
float RigidBody::GetOverallSpeed() const
{
	const Vec3  turning  = m_Mass.inertiaAxes.Inverse().Rotate( m_AngularVelocity );
	const float turnedSq = Dot( turning * turning, m_Mass.inertia ) / m_Mass.mass;
	return sqrtf( m_LinearVelocity.LengthSq() + turnedSq );
}
