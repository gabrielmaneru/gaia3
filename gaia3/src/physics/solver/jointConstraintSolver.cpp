#include "jointConstraintSolver.h"

#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/joints/joint.h>

RigidBody* JointConstraintSolver::GetMovingBody( RigidBody* body )
{
	// Note: A Static body can have a velocity, for when it changes type
	return body != nullptr && body->GetType() != BodyType::Static ? body : &m_Ground;
}

void JointConstraintSolver::Prepare( const std::vector<Joint*>& joints, float substepTime )
{
	m_SubstepTime = substepTime;
	m_Ground.SetType( BodyType::Static );
	m_Constraints.clear();
	for( Joint* joint : joints )
	{
		JointConstraint constraint;
		constraint.joint  = joint;
		constraint.first  = GetMovingBody( joint->GetFirst() );
		constraint.second = GetMovingBody( joint->GetSecond() );
		if( constraint.first->GetType() == BodyType::Dynamic || constraint.second->GetType() == BodyType::Dynamic )
		{
			m_Constraints.push_back( constraint );
		}
	}
}

void JointConstraintSolver::StartSubstep( bool bWarmStart )
{
	for( JointConstraint& constraint : m_Constraints )
	{
		Joint&     joint  = *constraint.joint;
		RigidBody& first  = *constraint.first;
		RigidBody& second = *constraint.second;
		if( !bWarmStart )
		{
			joint.m_PointImpulse    = Vec3::V_Zero;
			joint.m_FrictionImpulse = Vec3::V_Zero;
		}
		if( joint.GetTurnFriction() == 0.0f )
		{
			joint.m_FrictionImpulse = Vec3::V_Zero;
		}

		constraint.point.Prepare( first, second, joint.GetFirstPlace().position, joint.GetSecondPlace().position );
		constraint.point.WarmStart( first, second, joint.m_PointImpulse );
		constraint.friction.Prepare( first, second );
		constraint.friction.WarmStart( first, second, joint.m_FrictionImpulse );
		joint.UpdateLimits( first, second );
		for( JointLimit& limit : joint.m_Limits )
		{
			limit.impulse = bWarmStart ? limit.impulse : 0.0f;
			limit.axis.Push( first, second, limit.impulse );
		}
	}
}

void JointConstraintSolver::Solve( bool bPushBack )
{
	// Note: The friction first and what keeps them together last, as coming apart is worse than turning too much
	for( const JointConstraint& constraint : m_Constraints )
	{
		Joint&      joint    = *constraint.joint;
		const float friction = joint.GetTurnFriction();
		if( friction > 0.0f )
		{
			constraint.friction.Solve( *constraint.first, *constraint.second, friction * m_SubstepTime, joint.m_FrictionImpulse );
		}
		for( JointLimit& limit : joint.m_Limits )
		{
			if( limit.bMotor )
			{
				SolveMotor( constraint, limit );
			}
			else
			{
				SolveLimit( constraint, limit, bPushBack );
			}
		}
		if( joint.HoldsPoint() )
		{
			SolvePoint( constraint, bPushBack );
		}
	}
}

ConstraintSpring JointConstraintSolver::MakeSpring( float distance ) const
{
	// Note: Stiffer than a contact, or a light hand under a heavy chest pulls its joint apart. Even stiffer, a heavy weight on a
	// chain never comes to rest
	constexpr float kMaxFrequency = 600.0f;
	constexpr float kDamping      = 10.0f;
	constexpr float kMaxSpeed     = 10.0f;

	ConstraintSpring spring( distance, Min( kMaxFrequency, 2.5f / m_SubstepTime ), kDamping, m_SubstepTime );
	spring.speed = Clamp( spring.speed, -kMaxSpeed, kMaxSpeed );
	return spring;
}

void JointConstraintSolver::SolvePoint( const JointConstraint& constraint, bool bPushBack ) const
{
	const Vec3&            stretch = constraint.point.GetStretch();
	const ConstraintSpring spring  = bPushBack ? MakeSpring( stretch.Length() ) : ConstraintSpring();
	const Vec3             speed   = NormalizeSafe( stretch ) * Scalar( -spring.speed );
	constraint.point.Solve( *constraint.first, *constraint.second, speed, spring, constraint.joint->m_PointImpulse );
}

void JointConstraintSolver::SolveMotor( const JointConstraint& constraint, JointLimit& motor ) const
{
	const float maxImpulse = motor.maxForce * m_SubstepTime;
	const float speed      = motor.axis.GetSpeed( *constraint.first, *constraint.second );
	const float impulse    = Clamp( motor.impulse + ( motor.speed - speed ) * motor.axis.mass, -maxImpulse, maxImpulse );
	motor.axis.Push( *constraint.first, *constraint.second, impulse - motor.impulse );
	motor.impulse = impulse;
}

void JointConstraintSolver::SolveLimit( const JointConstraint& constraint, JointLimit& limit, bool bPushBack ) const
{
	ConstraintSpring spring;
	if( limit.bOnlyPushes && limit.distance < 0.0f )
	{
		// Note: It can still move by the room left
		spring.speed = limit.distance / m_SubstepTime;
	}
	else if( limit.frequency > 0.0f )
	{
		// Note: As soft in every pass, or the last ones would hold it still
		spring = ConstraintSpring( limit.distance, limit.frequency, limit.damping, m_SubstepTime );
	}
	else if( bPushBack )
	{
		spring = MakeSpring( limit.distance );
	}

	const float speed   = limit.axis.GetSpeed( *constraint.first, *constraint.second );
	float       impulse = limit.impulse + ( spring.speed - speed ) * limit.axis.mass * spring.stiffness - limit.impulse * spring.give;
	if( limit.bOnlyPushes )
	{
		impulse = Max( impulse, 0.0f );
	}
	limit.axis.Push( *constraint.first, *constraint.second, impulse - limit.impulse );
	limit.impulse = impulse;
}
