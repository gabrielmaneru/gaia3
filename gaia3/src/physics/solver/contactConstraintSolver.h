#pragma once

#include <core/types.h>
#include <math/vector.h>
#include <physics/contacts/contactManifold.h>
#include <physics/rigidBody.h>
#include <physics/solver/constraintAxis.h>
#include <physics/solver/constraintSpring.h>

#include <vector>

class Collider;

// What the solver pushed with at a contact point in a step, the same on both bodies in opposite directions
struct ContactImpulse
{
	float normal = 0.0f;

	// Note: On the second body, along the surface
	Vec3 friction = Vec3::V_Zero;
};

// Two colliders touching. One and a mesh have a contact for each direction they touch from
struct Contact
{
	Collider*       first  = nullptr;
	Collider*       second = nullptr;
	ContactManifold manifold;

	// Note: One for each of the manifold's points
	ContactImpulse impulses[ContactManifold::kMaxPoints];

	// Note: What the rolling friction turned the second body with, and the first the other way
	Vec3 turnImpulse = Vec3::V_Zero;
};

// The Solver's part that keeps touching bodies apart, by pushing at each contact point just enough to stop them from
// getting closer
class ContactConstraintSolver
{
public:
	// Note: The contacts have to stay where they are until the step ends
	void Prepare( std::vector<Contact>& contacts, float substepTime );

	// Note: Starts a substep, from the impulses of the last one or from none
	void WarmStart();
	void ClearImpulses();

	// Note: Once over every contact. bPushOut also pushes out of the overlap
	void Solve( bool bPushOut );

	// Note: Once all the substeps are done
	void Bounce();

private:
	struct PointConstraint
	{
		ConstraintAxis normal;
		ConstraintAxis tangents[2];

		// Note: The point in each body's space, which move apart as the overlap goes
		Vec3 onFirst;
		Vec3 onSecond;

		float hitSpeed = 0.0f;

		// Note: In any of the substeps, as a hit can be over before the last one
		bool bPushed = false;
	};

	struct ContactConstraint
	{
		Contact*        contact         = nullptr;
		RigidBody*      first           = nullptr;
		RigidBody*      second          = nullptr;
		float           friction        = 0.0f;
		float           restitution     = 0.0f;
		float           rollingFriction = 0.0f;
		PointConstraint points[ContactManifold::kMaxPoints];

		// Note: Around the world's axes. Only with rolling friction
		ConstraintAxis turns[3];
	};

	// Note: The ground for a collider that never moves
	RigidBody* GetMovingBody( const Collider& collider );

	static void SolveRolling( ContactConstraint& constraint );
	static void SolveFriction( ContactConstraint& constraint, u32 pointIndex );
	void        SolveNormal( ContactConstraint& constraint, u32 pointIndex, bool bPushOut ) const;
	static void PushApart( ContactConstraint& constraint, u32 pointIndex, const ConstraintSpring& spring );

	// Note: Negative once they are apart
	static float GetDepth( const ContactConstraint& constraint, u32 pointIndex );

	std::vector<ContactConstraint> m_Constraints;
	RigidBody                      m_Ground;
	float                          m_SubstepTime = 0.0f;
};
