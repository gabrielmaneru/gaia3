#include "springJoint.h"

#include <core/editor/debugDraw.h>
#include <core/math/mathDefines.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <math.h>

SpringJoint::SpringJoint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const Vec3& onFirst, const Vec3& onSecond )
    : Joint( first, firstBody, second, secondBody, RigidTransform( onFirst, Quat::V_Identity ) ), m_Length( ( onSecond - onFirst ).Length() )
{
	RigidTransform frame = GetSecondFrame();
	frame.position += frame.rotation.Rotate( onSecond - onFirst );
	SetSecondFrame( frame );
	SetBodiesCollide( true );

	m_Limits.resize( kLimitCount );
	m_Limits[kShortest].bOnlyPushes = true;
	m_Limits[kLongest].bOnlyPushes  = true;
}

void SpringJoint::SetLength( float length )
{
	GAIA_ASSERT( length >= 0.0f );
	Change( m_Length, length );
}

void SpringJoint::SetSpring( float frequency, float damping )
{
	GAIA_ASSERT( frequency >= 0.0f && damping >= 0.0f );
	Change( m_Frequency, frequency );
	Change( m_Damping, damping );
}

void SpringJoint::SetRange( float shortest, float longest )
{
	GAIA_ASSERT( shortest >= 0.0f && shortest <= longest );
	Change( m_Shortest, shortest );
	Change( m_Longest, longest );
}

float SpringJoint::GetDistance() const
{
	return Joint::GetStretch().Length();
}

void SpringJoint::UpdateLimits( const SolverBody& first, const SolverBody& second )
{
	// Note: Both bodies are pushed along the line between their points, so any point of the line gives the same turn
	const Vec3  fromFirst  = GetFromFirst( first );
	const Vec3  fromSecond = GetFromSecond( second );
	const Vec3  stretch    = GetStretch( first, second );
	const Vec3  along      = NormalizeSafe( stretch, Vec3::V_Up );
	const float distance   = stretch.Length();

	JointLimit& spring = m_Limits[kSpring];
	spring.axis        = m_Frequency > 0.0f ? ConstraintAxis( first, second, fromFirst, fromSecond, along ) : ConstraintAxis();
	spring.distance    = m_Length - distance;
	spring.frequency   = m_Frequency * 2.0f * kPi;
	spring.damping     = m_Damping;

	JointLimit& shortest = m_Limits[kShortest];
	shortest.axis        = ConstraintAxis( first, second, fromFirst, fromSecond, along );
	shortest.distance    = m_Shortest - distance;

	JointLimit& longest = m_Limits[kLongest];
	longest.axis        = ConstraintAxis( first, second, fromFirst, fromSecond, -along );
	longest.distance    = distance - m_Longest;
}

void SpringJoint::Editor_DebugDrawOwn( const RigidTransform& first, const RigidTransform& second ) const
{
	constexpr int   kTurns  = 8;
	constexpr int   kPoints = kTurns * 12;
	constexpr float kRadius = 0.06f;

	const Vec3& from = first.position;
	const Vec3& to   = second.position;
	Vec3        right;
	Vec3        back;
	GetPerpendicularAxes( NormalizeSafe( to - from, Vec3::V_Up ), right, back );
	Vec3 last = from;
	for( int i = 1; i <= kPoints; ++i )
	{
		// Note: The first and last turns end at the points
		const float along  = static_cast<float>( i ) / static_cast<float>( kPoints );
		const float around = along * static_cast<float>( kTurns ) * 2.0f * kPi;
		const float radius = i < kPoints ? kRadius : 0.0f;
		const Vec3  point  = Lerp( from, to, along ) + ( right * Scalar( cosf( around ) ) + back * Scalar( sinf( around ) ) ) * Scalar( radius );
		debugDraw::DrawLine( last, point, Color::V_Cyan, false );
		last = point;
	}
}
