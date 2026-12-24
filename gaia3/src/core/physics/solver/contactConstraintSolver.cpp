#include "contactConstraintSolver.h"

#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/collider.h>
#include <core/physics/physicsActor.h>
#include <core/physics/solver/solverBody.h>

#include <math.h>

void ContactConstraintSolver::Prepare( const std::vector<SolverContact>& contacts, float substepTime )
{
	m_SubstepTime = substepTime;
	m_Constraints.clear();
	for( const SolverContact& solved : contacts )
	{
		const Contact&     contact        = *solved.contact;
		const Collider&    firstCollider  = contact.first->GetActor()->GetCollider();
		const Collider&    secondCollider = contact.second->GetActor()->GetCollider();
		ContactConstraint& constraint     = m_Constraints.emplace_back();
		constraint.contact                = solved.contact;
		constraint.first                  = solved.first;
		constraint.second                 = solved.second;
		constraint.friction               = sqrtf( firstCollider.GetFriction() * secondCollider.GetFriction() );
		constraint.restitution            = Max( firstCollider.GetRestitution(), secondCollider.GetRestitution() );
		constraint.rollingFriction        = Max( firstCollider.GetRollingFriction(), secondCollider.GetRollingFriction() );

		const SolverBody& first     = *constraint.first;
		const SolverBody& second    = *constraint.second;
		const Quat        toWorld   = first.GetOrientation();
		const Quat        fromWorld = second.GetOrientation().Inverse();
		const Vec3        between   = second.GetCentroid() - first.GetCentroid();
		constraint.normal           = toWorld.Rotate( contact.manifold.normal );
		Vec3 tangents[2];
		GetPerpendicularAxes( constraint.normal, tangents[0], tangents[1] );

		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			const Vec3       fromFirst      = first.GetFromCentroid( contact.manifold.points[i].position );
			const Vec3       fromSecond     = fromFirst - between;
			PointConstraint& point          = constraint.points[i];
			point.normal                    = ConstraintAxis( first, second, fromFirst, fromSecond, constraint.normal );
			point.tangents[0]               = ConstraintAxis( first, second, fromFirst, fromSecond, tangents[0] );
			point.tangents[1]               = ConstraintAxis( first, second, fromFirst, fromSecond, tangents[1] );
			point.onFirst                   = toWorld.Inverse().Rotate( fromFirst );
			point.onSecond                  = fromWorld.Rotate( fromSecond );
			point.hitSpeed                  = -point.normal.GetSpeed( first, second );
			constraint.impulses[i].normal   = contact.impulses[i].normal;
			constraint.impulses[i].friction = toWorld.Rotate( contact.impulses[i].friction );
		}

		if( constraint.rollingFriction > 0.0f )
		{
			constraint.turnImpulse = toWorld.Rotate( contact.turnImpulse );
			constraint.rolling.Prepare( first, second );
		}
	}
}

void ContactConstraintSolver::WarmStart()
{
	for( ContactConstraint& constraint : m_Constraints )
	{
		for( u32 i = 0; i < constraint.contact->manifold.pointCount; ++i )
		{
			const PointConstraint& point   = constraint.points[i];
			ContactImpulse&        impulse = constraint.impulses[i];

			// Note: Removes the part along the normal, which can have turned since the last step
			impulse.friction -= constraint.normal * Scalar( impulse.friction.Dot( constraint.normal ) );

			point.normal.Push( *constraint.first, *constraint.second, impulse.normal );
			for( const ConstraintAxis& tangent : point.tangents )
			{
				tangent.Push( *constraint.first, *constraint.second, impulse.friction.Dot( tangent.direction ) );
			}
		}

		constraint.rolling.WarmStart( *constraint.first, *constraint.second, constraint.turnImpulse );
	}
}

void ContactConstraintSolver::ClearImpulses()
{
	for( ContactConstraint& constraint : m_Constraints )
	{
		constraint.turnImpulse = Vec3::V_Zero;
		for( ContactImpulse& impulse : constraint.impulses )
		{
			impulse = ContactImpulse();
		}
	}
}

void ContactConstraintSolver::Solve( bool bPushOut )
{
	// Note: The normals go last and hold best, as overlapping is worse than sliding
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
	// Note: Slower hits don't bounce, or a body would never come to rest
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

void ContactConstraintSolver::StoreImpulses()
{
	for( const ContactConstraint& constraint : m_Constraints )
	{
		Contact&   contact = *constraint.contact;
		const Quat toFirst = constraint.first->GetOrientation().Inverse();
		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			contact.impulses[i].normal   = constraint.impulses[i].normal;
			contact.impulses[i].friction = toFirst.Rotate( constraint.impulses[i].friction );
		}
		contact.turnImpulse = toFirst.Rotate( constraint.turnImpulse );
	}
}

void ContactConstraintSolver::SolveRolling( ContactConstraint& constraint )
{
	if( constraint.rollingFriction == 0.0f )
		return;

	float pressed = 0.0f;
	for( const ContactImpulse& impulse : constraint.impulses )
	{
		pressed += impulse.normal;
	}
	constraint.rolling.Solve( *constraint.first, *constraint.second, constraint.rollingFriction * pressed, constraint.turnImpulse );
}

void ContactConstraintSolver::SolveFriction( ContactConstraint& constraint, u32 pointIndex )
{
	const PointConstraint& point   = constraint.points[pointIndex];
	ContactImpulse&        impulse = constraint.impulses[pointIndex];

	// Note: The impulse that stops the sliding, limited by how hard the bodies press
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
		// Note: The bodies are apart, so they can still approach as far as the gap
		spring.speed = depth / m_SubstepTime;
	}
	else if( bPushOut && depth > 0.0f )
	{
		// Note: With so much damping it moves out slowly, as a stiff push shakes tall stacks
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
	ContactImpulse&  impulse = constraint.impulses[pointIndex];

	// Note: A pass can take back what another one pushed too much, but the total never pulls
	const float speed  = point.normal.GetSpeed( *constraint.first, *constraint.second );
	const float pushed = Max( impulse.normal + ( spring.speed - speed ) * point.normal.mass * spring.stiffness - impulse.normal * spring.give, 0.0f );
	point.normal.Push( *constraint.first, *constraint.second, pushed - impulse.normal );
	impulse.normal = pushed;
	point.bPushed  = point.bPushed || pushed > 0.0f;
}

float ContactConstraintSolver::GetDepth( const ContactConstraint& constraint, u32 pointIndex )
{
	const PointConstraint& point      = constraint.points[pointIndex];
	const SolverBody&      first      = *constraint.first;
	const SolverBody&      second     = *constraint.second;
	const Vec3             between    = second.GetCentroid() - first.GetCentroid();
	const Vec3             fromFirst  = first.GetOrientation().Rotate( point.onFirst );
	const Vec3             fromSecond = second.GetOrientation().Rotate( point.onSecond );
	return constraint.contact->manifold.points[pointIndex].depth - ( between + fromSecond - fromFirst ).Dot( constraint.normal );
}
