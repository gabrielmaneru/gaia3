#pragma once

#include <core/math/vector.h>
#include <core/physics/contacts/contactManifold.h>
#include <core/physics/solver/constraintAxis.h>
#include <core/physics/solver/constraintSpring.h>
#include <core/physics/solver/turnFriction.h>
#include <core/system/types.h>

#include <vector>

class RigidBody;
class SolverBody;

// What the solver pushed with at a contact point in a step, the same on both bodies in opposite directions
struct ContactImpulse
{
	float normal = 0.0f;

	// Note: On the second body, along the surface
	Vec3 friction = Vec3::V_Zero;
};

// Two bodies touching, all of it in the first one's space. One and a mesh have a contact for each direction they touch from
struct Contact
{
	RigidBody*      first  = nullptr;
	RigidBody*      second = nullptr;
	ContactManifold manifold;

	// Note: One for each of the manifold's points
	ContactImpulse impulses[ContactManifold::kMaxPoints];

	// Note: What the rolling friction turned the second body with, and the first the other way
	Vec3 turnImpulse = Vec3::V_Zero;
};

// One of an island, with its bodies there
struct SolverContact
{
	Contact*    contact = nullptr;
	SolverBody* first   = nullptr;
	SolverBody* second  = nullptr;
};

// The Solver's part that keeps touching bodies apart, by pushing at each contact point just enough to stop them from
// getting closer
class ContactConstraintSolver
{
public:
	// Note: They have to stay where they are until the step ends
	void Prepare( const std::vector<SolverContact>& contacts, float substepTime );

	// Note: Starts a substep, from the impulses of the last one or from none
	void WarmStart();
	void ClearImpulses();

	// Note: Once over every contact. bPushOut also pushes out of the overlap
	void Solve( bool bPushOut );

	// Note: Once all the substeps are done
	void Bounce();

	// Note: Gives each contact what it pushed with, in the first body's space as the step leaves it, so the next one starts with the same
	void StoreImpulses();

private:
	struct PointConstraint
	{
		ConstraintAxis normal;
		ConstraintAxis tangents[2];

		// Note: The point in each body's space, from its centroid, which move apart as the overlap goes
		Vec3 onFirst;
		Vec3 onSecond;

		float hitSpeed = 0.0f;

		// Note: In any of the substeps, as a hit can be over before the last one
		bool bPushed = false;
	};

	struct ContactConstraint
	{
		Contact*    contact = nullptr;
		SolverBody* first   = nullptr;
		SolverBody* second  = nullptr;

		// Note: Along the world's axes, these too
		Vec3           normal;
		ContactImpulse impulses[ContactManifold::kMaxPoints];
		Vec3           turnImpulse;

		float           friction        = 0.0f;
		float           restitution     = 0.0f;
		float           rollingFriction = 0.0f;
		PointConstraint points[ContactManifold::kMaxPoints];
		TurnFriction    rolling;
	};

	static void SolveRolling( ContactConstraint& constraint );
	static void SolveFriction( ContactConstraint& constraint, u32 pointIndex );
	void        SolveNormal( ContactConstraint& constraint, u32 pointIndex, bool bPushOut ) const;
	static void PushApart( ContactConstraint& constraint, u32 pointIndex, const ConstraintSpring& spring );

	// Note: Negative once they are apart
	static float GetDepth( const ContactConstraint& constraint, u32 pointIndex );

	std::vector<ContactConstraint> m_Constraints;
	float                          m_SubstepTime = 0.0f;
};
