#include "ballJoint.h"

#include <core/log.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>

#include <math.h>

BallJoint::BallJoint( RigidBody* first, RigidBody* second, const RigidTransform& place )
    : Joint( first, second, place )
{
	m_Limits.resize( kLimitCount );
	m_Limits[kCone].bOnlyPushes      = true;
	m_Limits[kLowTwist].bOnlyPushes  = true;
	m_Limits[kHighTwist].bOnlyPushes = true;
}

void BallJoint::SetCone( float angle )
{
	GAIA_ASSERT( angle > 0.0f );
	Change( m_Cone, angle );
}

void BallJoint::SetTwist( float lowest, float highest )
{
	GAIA_ASSERT( lowest <= highest );
	Change( m_LowestTwist, lowest );
	Change( m_HighestTwist, highest );
}

float BallJoint::GetLean() const
{
	const Vec3 firstAxis  = GetFirstWorldFrame().rotation.Rotate( Vec3::V_Up );
	const Vec3 secondAxis = GetSecondWorldFrame().rotation.Rotate( Vec3::V_Up );
	return atan2f( Cross( firstAxis, secondAxis ).Length(), firstAxis.Dot( secondAxis ) );
}

float BallJoint::GetTwist() const
{
	return GetTurnAround( Vec3::V_Up, m_LowestTwist, m_HighestTwist );
}

void BallJoint::UpdateLimits( const RigidBody& first, const RigidBody& second )
{
	UpdateCone( first, second );
	UpdateTwist( first, second );
}

void BallJoint::UpdateCone( const RigidBody& first, const RigidBody& second )
{
	JointLimit& limit = m_Limits[kCone];
	limit.axis        = ConstraintAxis();
	if( m_Cone >= kPi )
		return;

	// Note: Around the axis that brings the second's back to the first's
	const RigidTransform frame = GetFirstWorldFrame();
	const Vec3           back  = Cross( GetSecondWorldFrame().rotation.Rotate( Vec3::V_Up ), frame.rotation.Rotate( Vec3::V_Up ) );
	limit.axis                 = ConstraintAxis::MakeTurn( first, second, NormalizeSafe( back, frame.rotation.Rotate( Vec3::V_Right ) ) );
	limit.distance             = GetLean() - m_Cone;
}

void BallJoint::UpdateTwist( const RigidBody& first, const RigidBody& second )
{
	// Note: How fast the twist changes, as it leans part of the turn around either axis isn't a twist. Not for the opposite way,
	// where there is no telling a lean from a twist
	constexpr float kMinShare  = 0.1f;
	const Vec3      firstAxis  = GetFirstWorldFrame().rotation.Rotate( Vec3::V_Up );
	const Vec3      secondAxis = GetSecondWorldFrame().rotation.Rotate( Vec3::V_Up );
	const Vec3      axis       = ( firstAxis + secondAxis ) / Scalar( Max( 1.0f + firstAxis.Dot( secondAxis ), kMinShare ) );

	UpdateRange( m_Limits[kLowTwist], m_Limits[kHighTwist], first, second, axis, GetTwist(), m_LowestTwist, m_HighestTwist );
}
