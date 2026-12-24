#include "joint.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/mathDefines.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/physics/physicsActor.h>
#include <core/physics/rigidBody.h>
#include <core/physics/solver/solverBody.h>
#include <core/system/log.h>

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

// Note: Takes a place in an actor's space, and gives it in the space of the body
RigidTransform MakeFrame( const RigidBody* body, const PhysicsActor& actor, const RigidTransform& place )
{
	if( body == nullptr )
		return actor.GetPose() * place;

	const RigidTransform local = body->GetActor() == &actor ? place : UnTransform( body->GetActor()->GetPose(), actor.GetPose() ) * place;
	return UnTransform( body->GetLocalPose(), local );
}

RigidTransform GetInterpolatedBodyPose( const RigidBody* body )
{
	return body != nullptr ? body->GetActor()->GetInterpolatedBodyPose( body->GetIndex() ) : RigidTransform::V_Identity;
}

void DrawLineFromCentroid( const RigidBody* body, const Vec3& point )
{
	if( body != nullptr )
	{
		const Vec3 centroid = TransformPoint( GetInterpolatedBodyPose( body ) * Inverse( body->GetLocalPose() ), body->GetLocalCentroid() );
		debugDraw::DrawLine( centroid, point, Color::V_White, false );
	}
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

void Joint::Editor_DebugDraw() const
{
	constexpr float kPointRadius = 0.04f;

	const RigidTransform first  = GetInterpolatedBodyPose( m_First ) * m_FirstFrame;
	const RigidTransform second = GetInterpolatedBodyPose( m_Second ) * m_SecondFrame;
	debugDraw::DrawSphere( Sphere( first.position, kPointRadius ), Color::V_White, false );
	if( HoldsPoint() )
	{
		debugDraw::DrawLine( first.position, second.position, Color::V_Orange, false );
	}
	DrawLineFromCentroid( m_First, first.position );
	DrawLineFromCentroid( m_Second, second.position );
	Editor_DebugDrawOwn( first, second );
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
	// Note: The turn between the frames, without the part that leans the axis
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

void Joint::Editor_DebugDrawRange( const RigidTransform& second, const Vec3& axis, const Vec3& pointer, float angle, float lowest, float highest )
{
	if( highest - lowest >= 2.0f * kPi )
		return;

	const auto getEndFn = [&]( float end ) { return TransformPoint( second, GetQuatFromRotationVector( axis * Scalar( end - angle ) ).Rotate( pointer ) ); };
	debugDraw::DrawLine( second.position, getEndFn( lowest ), Color::V_Pink, false );
	debugDraw::DrawLine( second.position, getEndFn( highest ), Color::V_Pink, false );
	debugDraw::DrawLine( second.position, getEndFn( angle ), Color::V_Yellow, false );
}
