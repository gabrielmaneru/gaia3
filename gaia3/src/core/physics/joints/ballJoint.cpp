#include "ballJoint.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <math.h>

namespace
{
void DrawCone( const RigidTransform& place, float angle, float length )
{
	constexpr int kSides     = 24;
	constexpr int kSideLines = 4;
	const auto    getRimFn   = [&]( int side ) {
		const float around = 2.0f * kPi * static_cast<float>( side ) / static_cast<float>( kSides );
		return TransformPoint( place, Vec3( sinf( angle ) * cosf( around ), cosf( angle ), sinf( angle ) * sinf( around ) ) * Scalar( length ) );
	};
	for( int i = 0; i < kSides; ++i )
	{
		debugDraw::DrawLine( getRimFn( i ), getRimFn( i + 1 ), Color::V_Cyan, false );
		if( i % ( kSides / kSideLines ) == 0 )
		{
			debugDraw::DrawLine( place.position, getRimFn( i ), Color::V_Cyan, false );
		}
	}
}
} // namespace

BallJoint::BallJoint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& place )
    : Joint( first, firstBody, second, secondBody, place )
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
	return GetLean( GetFirstWorldFrame().rotation, GetSecondWorldFrame().rotation );
}

float BallJoint::GetTwist() const
{
	return GetTwist( GetFirstWorldFrame().rotation, GetSecondWorldFrame().rotation );
}

void BallJoint::UpdateLimits( const SolverBody& first, const SolverBody& second )
{
	UpdateCone( first, second );
	UpdateTwist( first, second );
}

void BallJoint::Editor_DebugDrawOwn( const RigidTransform& first, const RigidTransform& second ) const
{
	constexpr float kConeLength  = 0.25f;
	constexpr float kTwistLength = 0.15f;

	// Note: Drawn below the joint, as a limb hangs from it
	if( m_Cone < kPi )
	{
		const RigidTransform flipped( first.position, first.rotation * GetQuatFromEuler( Vec3( 180.0f, 0.0f, 0.0f ) ) );
		DrawCone( flipped, m_Cone, kConeLength );
		debugDraw::DrawLine( second.position, TransformPoint( second, Vec3::V_Down * Scalar( kConeLength ) ), Color::V_Yellow, false );
	}
	Editor_DebugDrawRange( second, Vec3::V_Up, Vec3::V_Right * Scalar( kTwistLength ), GetTwist(), m_LowestTwist, m_HighestTwist );
}

float BallJoint::GetLean( const Quat& firstTurn, const Quat& secondTurn )
{
	const Vec3 firstAxis  = firstTurn.Rotate( Vec3::V_Up );
	const Vec3 secondAxis = secondTurn.Rotate( Vec3::V_Up );
	return atan2f( Cross( firstAxis, secondAxis ).Length(), firstAxis.Dot( secondAxis ) );
}

float BallJoint::GetTwist( const Quat& firstTurn, const Quat& secondTurn ) const
{
	return GetTurnAround( firstTurn, secondTurn, Vec3::V_Up, m_LowestTwist, m_HighestTwist );
}

void BallJoint::UpdateCone( const SolverBody& first, const SolverBody& second )
{
	JointLimit& limit = m_Limits[kCone];
	limit.axis        = ConstraintAxis();
	if( m_Cone >= kPi )
		return;

	// Note: The lean is around the axis that takes the second's axis back to the first's
	const Quat firstTurn  = GetFirstTurn( first );
	const Quat secondTurn = GetSecondTurn( second );
	const Vec3 back       = Cross( secondTurn.Rotate( Vec3::V_Up ), firstTurn.Rotate( Vec3::V_Up ) );
	limit.axis            = ConstraintAxis::MakeTurn( first, second, NormalizeSafe( back, firstTurn.Rotate( Vec3::V_Right ) ) );
	limit.distance        = GetLean( firstTurn, secondTurn ) - m_Cone;
}

void BallJoint::UpdateTwist( const SolverBody& first, const SolverBody& second )
{
	// Note: How fast the twist changes when the second turns around either axis, as part of that turn is a lean. When the axes are nearly
	// opposite, a lean and a twist look the same, so the share has a minimum
	constexpr float kMinShare  = 0.1f;
	const Quat      firstTurn  = GetFirstTurn( first );
	const Quat      secondTurn = GetSecondTurn( second );
	const Vec3      firstAxis  = firstTurn.Rotate( Vec3::V_Up );
	const Vec3      secondAxis = secondTurn.Rotate( Vec3::V_Up );
	const Vec3      axis       = ( firstAxis + secondAxis ) / Scalar( Max( 1.0f + firstAxis.Dot( secondAxis ), kMinShare ) );

	UpdateRange( m_Limits[kLowTwist], m_Limits[kHighTwist], first, second, axis, GetTwist( firstTurn, secondTurn ), m_LowestTwist, m_HighestTwist );
}
