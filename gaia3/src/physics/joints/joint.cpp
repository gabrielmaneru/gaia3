#include "joint.h"

#include <core/log.h>
#include <math/mathDefines.h>
#include <math/matrixTransforms.h>
#include <physics/rigidBody.h>

#include <math.h>

namespace
{
RigidTransform GetBodyPose( const RigidBody* body )
{
	return body != nullptr ? body->GetPose() : RigidTransform::V_Identity;
}
} // namespace

Joint::Joint( RigidBody* first, RigidBody* second, const RigidTransform& place )
    : m_First( first ), m_Second( second )
{
	GAIA_ASSERT( first != second );
	m_FirstFrame  = Inverse( GetBodyPose( first ) ) * place;
	m_SecondFrame = Inverse( GetBodyPose( second ) ) * place;
}

void Joint::WakeBodies()
{
	for( RigidBody* body : { m_First, m_Second } )
	{
		if( body != nullptr )
		{
			body->WakeUp();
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

float Joint::GetTurnAround( const Vec3& frameAxis, float lowest, float highest ) const
{
	// Note: What is left of the turn from one to the other without the part that leans the axis
	const Quat  turn   = GetFirstWorldFrame().rotation.Inverse() * GetSecondWorldFrame().rotation;
	const float angle  = 2.0f * atan2f( Vec3( turn.x, turn.y, turn.z ).Dot( frameAxis ), turn.w );
	const float middle = ( lowest + highest ) * 0.5f;
	return middle + remainderf( angle - middle, 2.0f * kPi );
}

void Joint::UpdateRange( JointLimit& low, JointLimit& high, const RigidBody& first, const RigidBody& second, const Vec3& axis, float angle, float lowest, float highest )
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
