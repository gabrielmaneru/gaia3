#include "joint.h"

#include <core/log.h>
#include <math/mathDefines.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <physics/physicsActor.h>
#include <physics/rigidBody.h>
#include <physics/solver/solverBody.h>

#include <math.h>

namespace
{
RigidTransform GetBodyPose( const RigidBody* body )
{
	return body != nullptr ? body->GetActor()->GetBodyPose( body->GetIndex() ) : RigidTransform::V_Identity;
}

RigidTransform GetBodyPoseFrom( const RigidBody* body, const Vec3& origin )
{
	return body != nullptr ? body->GetActor()->GetBodyPoseFrom( body->GetIndex(), origin ) : RigidTransform( -origin, Quat::V_Identity );
}

// Note: In the space of a body, from the space of any actor
RigidTransform MakeFrame( const RigidBody* body, const PhysicsActor& actor, const RigidTransform& place )
{
	if( body == nullptr )
		return actor.GetPose() * place;

	const RigidTransform local = body->GetActor() == &actor ? place : UnTransform( body->GetActor()->GetPose(), actor.GetPose() ) * place;
	return UnTransform( body->GetLocalPose(), local );
}
} // namespace

Joint::Joint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& place )
    : m_First( FindBody( first, firstBody ) ), m_Second( FindBody( second, secondBody ) )
{
	GAIA_ASSERT( m_First != m_Second );
	const PhysicsActor& actor = first != nullptr ? *first : *second;
	m_FirstFrame              = MakeFrame( m_First, actor, place );
	m_SecondFrame             = MakeFrame( m_Second, actor, place );
}

RigidBody* Joint::FindBody( PhysicsActor* actor, u32 body )
{
	return actor != nullptr ? &actor->GetMutableBody( body ) : nullptr;
}

void Joint::WakeBodies()
{
	for( RigidBody* body : { m_First, m_Second } )
	{
		if( body != nullptr )
		{
			body->GetActor()->WakeUp();
		}
	}
}

RigidTransform Joint::GetFirstWorldFrame() const
{
	return GetBodyPose( m_First ) * m_FirstFrame;
}

RigidTransform Joint::GetSecondWorldFrame() const
{
	return GetBodyPose( m_Second ) * m_SecondFrame;
}

Vec3 Joint::GetStretch() const
{
	const RigidBody* body   = m_First != nullptr ? m_First : m_Second;
	const Vec3       origin = body->GetActor()->GetPose().position;
	return ( GetBodyPoseFrom( m_Second, origin ) * m_SecondFrame ).position - ( GetBodyPoseFrom( m_First, origin ) * m_FirstFrame ).position;
}

Quat Joint::GetFirstTurn( const SolverBody& first ) const
{
	return Normalize( first.GetOrientation() * m_FirstFrame.rotation );
}

Quat Joint::GetSecondTurn( const SolverBody& second ) const
{
	return Normalize( second.GetOrientation() * m_SecondFrame.rotation );
}

Vec3 Joint::GetFromFirst( const SolverBody& first ) const
{
	return first.GetFromCentroid( m_FirstFrame.position );
}

Vec3 Joint::GetFromSecond( const SolverBody& second ) const
{
	return second.GetFromCentroid( m_SecondFrame.position );
}

Vec3 Joint::GetStretch( const SolverBody& first, const SolverBody& second ) const
{
	return ( second.GetCentroid() - first.GetCentroid() ) - GetFromFirst( first ) + GetFromSecond( second );
}

float Joint::GetTurnAround( const Quat& firstTurn, const Quat& secondTurn, const Vec3& frameAxis, float lowest, float highest )
{
	// Note: What is left of the turn from one to the other without the part that leans the axis
	const Quat  turn   = firstTurn.Inverse() * secondTurn;
	const float angle  = 2.0f * atan2f( Vec3( turn.x, turn.y, turn.z ).Dot( frameAxis ), turn.w );
	const float middle = ( lowest + highest ) * 0.5f;
	return middle + remainderf( angle - middle, 2.0f * kPi );
}

void Joint::UpdateRange( JointLimit& low, JointLimit& high, const SolverBody& first, const SolverBody& second, const Vec3& axis, float angle, float lowest, float highest )
{
	low.axis  = ConstraintAxis();
	high.axis = ConstraintAxis();
	if( highest - lowest >= 2.0f * kPi )
		return;

	low.axis      = ConstraintAxis::MakeTurn( first, second, axis );
	low.distance  = lowest - angle;
	high.axis     = ConstraintAxis::MakeTurn( first, second, -axis );
	high.distance = angle - highest;
}
