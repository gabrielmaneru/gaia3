#include "solverBody.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>

#include <math.h>

namespace
{
Quat Turn( const Quat& orientation, const Vec3& angularVelocity, float time )
{
	return Normalize( GetQuatFromRotationVector( angularVelocity * Scalar( time ) ) * orientation );
}
} // namespace

SolverBody::SolverBody( const BodyMass& mass, const RigidTransform& pose )
    : m_Mass( mass ), m_Pose( pose )
{
	m_CentroidPose = RigidTransform( pose.position + pose.rotation.Rotate( mass.centroid ), pose.rotation * mass.inertiaAxes );
}

SolverBody SolverBody::MakeWorld( const Vec3& origin )
{
	BodyMass mass;
	mass.type     = BodyType::Static;
	mass.centroid = origin;
	return SolverBody( mass, RigidTransform( -origin, Quat::V_Identity ) );
}

void SolverBody::SetOrientation( const Quat& orientation )
{
	m_Pose.rotation         = orientation;
	m_CentroidPose.rotation = orientation * m_Mass.inertiaAxes;
}

RigidTransform SolverBody::GetPoseAround( const Vec3& centroid, const Quat& orientation ) const
{
	return RigidTransform( centroid - orientation.Rotate( m_Mass.centroid ), orientation );
}

void SolverBody::UpdateVelocity( const Vec3& gravity, float stepTime )
{
	if( m_Mass.type != BodyType::Dynamic )
		return;

	m_LinearVelocity += ( gravity + m_Force * Scalar( GetInverseMass() ) ) * Scalar( stepTime );
	m_AngularVelocity += ApplyInverseInertia( m_Torque * Scalar( stepTime ) );
}

void SolverBody::UpdatePose( float stepTime )
{
	if( m_Mass.type == BodyType::Static || ( m_LinearVelocity == Vec3::V_Zero && m_AngularVelocity == Vec3::V_Zero ) )
		return;

	m_CentroidPose.position += m_LinearVelocity * Scalar( stepTime );
	UpdateOrientation( stepTime );
	m_Pose = GetPoseAround( m_CentroidPose.position, m_Pose.rotation );
}

void SolverBody::UpdateOrientation( float stepTime )
{
	// Note: Avoids rounding, so a body that doesn't turn never leans
	if( m_AngularVelocity == Vec3::V_Zero )
		return;

	if( m_Mass.type == BodyType::Kinematic )
	{
		SetOrientation( Turn( m_Pose.rotation, m_AngularVelocity, stepTime ) );
		return;
	}

	// Note: A free body keeps its angular momentum, so its velocity changes as its axes turn, like a thrown racket
	const Quat axes            = GetInertiaAxes();
	const Vec3 localMomentum   = axes.Inverse().Rotate( m_AngularVelocity ) * m_Mass.inertia;
	const Vec3 angularMomentum = axes.Rotate( localMomentum );

	// Note: Fast turns are split in smaller ones. Locked bodies need even smaller ones, as their turns aren't exact
	constexpr float kMaxPieces = 16.0f;
	const float     maxTurn    = m_Mass.HasLockedRotation() ? 0.1f : 0.5f;
	const float     pieces     = Clamp( ceilf( m_AngularVelocity.Length() * stepTime / maxTurn ), 1.0f, kMaxPieces );
	for( u32 i = 0; i < static_cast<u32>( pieces ); ++i )
	{
		if( m_Mass.HasLockedRotation() )
		{
			TurnLocked( angularMomentum, stepTime / pieces );
		}
		else
		{
			TurnFreely( angularMomentum, stepTime / pieces );
		}
		m_AngularVelocity = ApplyInverseInertia( angularMomentum );
	}
}

// Note: When two inertia axes are equal, there is an exact answer: the body goes around its momentum while it spins around the third axis. For
// any other body, this adds a small turn around one of the two, half before and half after. Each turn is exact, so even a thin body
// doesn't gain energy
void SolverBody::TurnFreely( const Vec3& angularMomentum, float stepTime )
{
	const Vec3 inverse( 1.0f / m_Mass.inertia.x, 1.0f / m_Mass.inertia.y, 1.0f / m_Mass.inertia.z );

	// Note: The third axis is the one that isn't in the most similar pair
	u32 third = 0;
	for( u32 i = 1; i < 3; ++i )
	{
		if( fabsf( inverse[( i + 1 ) % 3] - inverse[( i + 2 ) % 3] ) < fabsf( inverse[( third + 1 ) % 3] - inverse[( third + 2 ) % 3] ) )
		{
			third = i;
		}
	}
	const u32   first  = ( third + 1 ) % 3;
	const float shared = inverse[( third + 2 ) % 3];

	auto turnAroundFn = [&]( u32 axis, float time ) {
		// Note: In a cube or a rod this turn does nothing
		if( inverse[axis] == shared )
			return;

		Vec3 direction  = Vec3::V_Zero;
		direction[axis] = 1.0f;
		direction       = GetInertiaAxes().Rotate( direction );

		const float speed = angularMomentum.Dot( direction ) * ( inverse[axis] - shared );
		SetOrientation( Turn( m_Pose.rotation, direction * Scalar( speed ), time ) );
	};
	turnAroundFn( first, stepTime * 0.5f );
	turnAroundFn( third, stepTime );
	SetOrientation( Turn( m_Pose.rotation, angularMomentum * Scalar( shared ), stepTime ) );
	turnAroundFn( first, stepTime * 0.5f );
}

void SolverBody::TurnLocked( const Vec3& angularMomentum, float stepTime )
{
	// Note: Turns half the step only to get the velocity there. The velocity at the start would make it spin faster and faster
	const Quat startOrientation = m_Pose.rotation;
	SetOrientation( Turn( startOrientation, m_AngularVelocity, stepTime * 0.5f ) );
	const Vec3 halfVelocity = ApplyInverseInertia( angularMomentum );

	// Note: Then takes the whole step from the start
	SetOrientation( Turn( startOrientation, halfVelocity, stepTime ) );
}
