#include "springJoint.h"

#include <core/log.h>
#include <math/mathDefines.h>
#include <math/vectorTransforms.h>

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
	// Note: Both are pushed along the line between their points, so any place on it turns them the same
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
