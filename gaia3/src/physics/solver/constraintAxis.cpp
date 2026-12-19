#include "constraintAxis.h"

#include <math/vectorTransforms.h>
#include <physics/rigidBody.h>

ConstraintAxis::ConstraintAxis( const RigidBody& first, const RigidBody& second, const Vec3& point, const Vec3& _direction )
    : direction( _direction )
{
	firstTorque  = Cross( point - first.GetCentroid(), direction );
	secondTorque = Cross( point - second.GetCentroid(), direction );
	firstTurn    = first.ApplyInverseInertia( firstTorque );
	secondTurn   = second.ApplyInverseInertia( secondTorque );

	const float inverseMass = first.GetInverseMass() + second.GetInverseMass() + firstTorque.Dot( firstTurn ) + secondTorque.Dot( secondTurn );
	mass                    = inverseMass > 0.0f ? 1.0f / inverseMass : 0.0f;
}

ConstraintAxis ConstraintAxis::MakeTurn( const RigidBody& first, const RigidBody& second, const Vec3& axis )
{
	ConstraintAxis turn;
	turn.firstTorque  = axis;
	turn.secondTorque = axis;
	turn.firstTurn    = first.ApplyInverseInertia( axis );
	turn.secondTurn   = second.ApplyInverseInertia( axis );

	const float inverseMass = axis.Dot( turn.firstTurn + turn.secondTurn );
	turn.mass               = inverseMass > 0.0f ? 1.0f / inverseMass : 0.0f;
	return turn;
}

float ConstraintAxis::GetSpeed( const RigidBody& first, const RigidBody& second ) const
{
	return direction.Dot( second.GetLinearVelocity() - first.GetLinearVelocity() ) + secondTorque.Dot( second.GetAngularVelocity() ) - firstTorque.Dot( first.GetAngularVelocity() );
}

void ConstraintAxis::Push( RigidBody& first, RigidBody& second, float impulse ) const
{
	first.AddVelocity( -direction * Scalar( impulse * first.GetInverseMass() ), -firstTurn * Scalar( impulse ) );
	second.AddVelocity( direction * Scalar( impulse * second.GetInverseMass() ), secondTurn * Scalar( impulse ) );
}
