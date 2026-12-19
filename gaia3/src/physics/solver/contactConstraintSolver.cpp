#include "contactConstraintSolver.h"

#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/collider/collider.h>

#include <math.h>

RigidBody* ContactConstraintSolver::GetMovingBody( const Collider& collider )
{
	// Note: A Static body can have a velocity, for when it changes type
	RigidBody* body = collider.GetBody();
	return body != nullptr && body->GetType() != BodyType::Static ? body : &m_Ground;
}

void ContactConstraintSolver::Prepare( std::vector<Contact>& contacts, float substepTime )
{
	m_SubstepTime = substepTime;
	m_Ground.SetType( BodyType::Static );
	m_Constraints.clear();
	for( Contact& contact : contacts )
	{
		ContactConstraint& constraint = m_Constraints.emplace_back();
		constraint.contact            = &contact;
		constraint.first              = GetMovingBody( *contact.first );
		constraint.second             = GetMovingBody( *contact.second );
		constraint.friction           = sqrtf( contact.first->GetFriction() * contact.second->GetFriction() );
		constraint.restitution        = Max( contact.first->GetRestitution(), contact.second->GetRestitution() );
		constraint.rollingFriction    = Max( contact.first->GetRollingFriction(), contact.second->GetRollingFriction() );

		const RigidBody& first  = *constraint.first;
		const RigidBody& second = *constraint.second;
		const Vec3       normal = contact.manifold.normal;
		Vec3             tangents[2];
		GetPerpendicularAxes( normal, tangents[0], tangents[1] );

		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			const Vec3       position = contact.manifold.points[i].position;
			PointConstraint& point    = constraint.points[i];
			point.normal              = ConstraintAxis( first, second, position, normal );
			point.tangents[0]         = ConstraintAxis( first, second, position, tangents[0] );
			point.tangents[1]         = ConstraintAxis( first, second, position, tangents[1] );
			point.onFirst             = first.GetOrientation().Inverse().Rotate( position - first.GetPose().position );
			point.onSecond            = second.GetOrientation().Inverse().Rotate( position - second.GetPose().position );
			point.hitSpeed            = -point.normal.GetSpeed( first, second );
		}

		if( constraint.rollingFriction == 0.0f )
		{
			contact.turnImpulse = Vec3::V_Zero;
			continue;
		}
		constraint.turns[0] = ConstraintAxis::MakeTurn( first, second, Vec3::V_Right );
		constraint.turns[1] = ConstraintAxis::MakeTurn( first, second, Vec3::V_Up );
		constraint.turns[2] = ConstraintAxis::MakeTurn( first, second, Vec3::V_Front );
	}
}

void ContactConstraintSolver::WarmStart()
{
	for( ContactConstraint& constraint : m_Constraints )
	{
		const Vec3 normal = constraint.contact->manifold.normal;
		for( u32 i = 0; i < constraint.contact->manifold.pointCount; ++i )
		{
			const PointConstraint& point   = constraint.points[i];
			ContactImpulse&        impulse = constraint.contact->impulses[i];

			// Note: The normal can have turned since the last step
			impulse.friction -= normal * Scalar( impulse.friction.Dot( normal ) );

			point.normal.Push( *constraint.first, *constraint.second, impulse.normal );
			for( const ConstraintAxis& tangent : point.tangents )
			{
				tangent.Push( *constraint.first, *constraint.second, impulse.friction.Dot( tangent.direction ) );
			}
		}

		for( const ConstraintAxis& turn : constraint.turns )
		{
			turn.Push( *constraint.first, *constraint.second, constraint.contact->turnImpulse.Dot( turn.secondTorque ) );
		}
	}
}

void ContactConstraintSolver::ClearImpulses()
{
	for( ContactConstraint& constraint : m_Constraints )
	{
		constraint.contact->turnImpulse = Vec3::V_Zero;
		for( ContactImpulse& impulse : constraint.contact->impulses )
		{
			impulse = ContactImpulse();
		}
	}
}

void ContactConstraintSolver::Solve( bool bPushOut )
{
	// Note: The normals last, as bodies going into each other is worse than sliding
	for( ContactConstraint& constraint : m_Constraints )
	{
		SolveRolling( constraint );
		for( u32 i = 0; i < constraint.contact->manifold.pointCount; ++i )
		{
			SolveFriction( constraint, i );
		}
		for( u32 i = 0; i < constraint.contact->manifold.pointCount; ++i )
		{
			SolveNormal( constraint, i, bPushOut );
		}
	}
}

void ContactConstraintSolver::Bounce()
{
	// Note: Slower hits don't bounce, or a body at rest never would be
	constexpr float kMinHitSpeed = 0.5f;

	for( ContactConstraint& constraint : m_Constraints )
	{
		for( u32 i = 0; i < constraint.contact->manifold.pointCount; ++i )
		{
			const PointConstraint& point = constraint.points[i];
			if( constraint.restitution == 0.0f || point.hitSpeed < kMinHitSpeed || !point.bPushed )
				continue;

			ConstraintSpring bounce;
			bounce.speed = point.hitSpeed * constraint.restitution;
			PushApart( constraint, i, bounce );
		}
	}
}

void ContactConstraintSolver::SolveRolling( ContactConstraint& constraint )
{
	if( constraint.rollingFriction == 0.0f )
		return;

	// Note: One axis after the other, as a long body that leans turns around the others too
	Vec3& turnImpulse = constraint.contact->turnImpulse;
	for( const ConstraintAxis& turn : constraint.turns )
	{
		const float push = -turn.GetSpeed( *constraint.first, *constraint.second ) * turn.mass;
		turn.Push( *constraint.first, *constraint.second, push );
		turnImpulse += turn.secondTorque * Scalar( push );
	}

	float pressed = 0.0f;
	for( const ContactImpulse& impulse : constraint.contact->impulses )
	{
		pressed += impulse.normal;
	}

	// Note: Takes back what is over the limit
	const float maxTurn = constraint.rollingFriction * pressed;
	const float length  = turnImpulse.Length();
	if( length <= maxTurn )
		return;

	const Vec3 excess = turnImpulse * Scalar( 1.0f - maxTurn / length );
	for( const ConstraintAxis& turn : constraint.turns )
	{
		turn.Push( *constraint.first, *constraint.second, -excess.Dot( turn.secondTorque ) );
	}
	turnImpulse -= excess;
}

void ContactConstraintSolver::SolveFriction( ContactConstraint& constraint, u32 pointIndex )
{
	const PointConstraint& point   = constraint.points[pointIndex];
	ContactImpulse&        impulse = constraint.contact->impulses[pointIndex];

	// Note: As much as it takes to stop the sliding, up to a share of how hard they press
	Vec3 friction = impulse.friction;
	for( const ConstraintAxis& tangent : point.tangents )
	{
		friction -= tangent.direction * Scalar( tangent.GetSpeed( *constraint.first, *constraint.second ) * tangent.mass );
	}

	const float maxFriction = constraint.friction * impulse.normal;
	const float length      = friction.Length();
	if( length > maxFriction )
	{
		friction *= Scalar( maxFriction / length );
	}

	const Vec3 change = friction - impulse.friction;
	impulse.friction  = friction;
	for( const ConstraintAxis& tangent : point.tangents )
	{
		tangent.Push( *constraint.first, *constraint.second, change.Dot( tangent.direction ) );
	}
}

void ContactConstraintSolver::SolveNormal( ContactConstraint& constraint, u32 pointIndex, bool bPushOut ) const
{
	const float      depth = GetDepth( constraint, pointIndex );
	ConstraintSpring spring;
	if( depth < 0.0f )
	{
		// Note: Apart, they can still get closer by the gap between them
		spring.speed = depth / m_SubstepTime;
	}
	else if( bPushOut && depth > 0.0f )
	{
		// Note: Damped so much it only creeps out, as a stiff push shakes tall stacks
		constexpr float kMaxFrequency = 360.0f;
		constexpr float kDamping      = 10.0f;
		constexpr float kMaxSpeed     = 3.0f;
		spring                        = ConstraintSpring( depth, Min( kMaxFrequency, 1.5f / m_SubstepTime ), kDamping, m_SubstepTime );
		spring.speed                  = Min( spring.speed, kMaxSpeed );
	}
	PushApart( constraint, pointIndex, spring );
}

void ContactConstraintSolver::PushApart( ContactConstraint& constraint, u32 pointIndex, const ConstraintSpring& spring )
{
	PointConstraint& point   = constraint.points[pointIndex];
	ContactImpulse&  impulse = constraint.contact->impulses[pointIndex];

	// Note: One pass can take back what another pushed too much, but all of them together never pull
	const float speed  = point.normal.GetSpeed( *constraint.first, *constraint.second );
	const float pushed = Max( impulse.normal + ( spring.speed - speed ) * point.normal.mass * spring.stiffness - impulse.normal * spring.give, 0.0f );
	point.normal.Push( *constraint.first, *constraint.second, pushed - impulse.normal );
	impulse.normal = pushed;
	point.bPushed  = point.bPushed || pushed > 0.0f;
}

float ContactConstraintSolver::GetDepth( const ContactConstraint& constraint, u32 pointIndex )
{
	const PointConstraint& point    = constraint.points[pointIndex];
	const Vec3             onFirst  = constraint.first->GetPose().position + constraint.first->GetOrientation().Rotate( point.onFirst );
	const Vec3             onSecond = constraint.second->GetPose().position + constraint.second->GetOrientation().Rotate( point.onSecond );
	return constraint.contact->manifold.points[pointIndex].depth - ( onSecond - onFirst ).Dot( point.normal.direction );
}
