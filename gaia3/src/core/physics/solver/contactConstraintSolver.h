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

// The impulses at a contact point in a step. Both bodies get the same, in opposite directions
struct ContactImpulse
{
	float normal = 0.0f;

	// Note: The impulse on the second body, along the surface
	Vec3 friction = Vec3::V_Zero;
};

// Two bodies that touch, in the first one's space. A body and a mesh have one contact for each direction in which they touch
struct Contact
{
	RigidBody*      first  = nullptr;
	RigidBody*      second = nullptr;
	ContactManifold manifold;

	// Note: One for each of the manifold's points
	ContactImpulse impulses[ContactManifold::kMaxPoints];

	// Note: What the rolling friction turned the second body with. The first got the opposite
	Vec3 turnImpulse = Vec3::V_Zero;
};

// A contact of an island, with its two solver bodies
struct SolverContact
{
	Contact*    contact = nullptr;
	SolverBody* first   = nullptr;
	SolverBody* second  = nullptr;
};

// The part of the Solver that keeps bodies from overlapping. At each contact point it pushes just enough to stop them from getting closer
class ContactConstraintSolver
{
public:
	// Note: The contacts can't move in memory until the step ends
	void Prepare( const std::vector<SolverContact>& contacts, float substepTime );

	// Note: Starts a substep, from the last impulses or from none
	void WarmStart();
	void ClearImpulses();

	// Note: One pass over all the contacts. With bPushOut it also pushes the bodies out of their overlap
	void Solve( bool bPushOut );

	// Note: Called after all the substeps
	void Bounce();

	// Note: Saves the impulses in the contacts, in the first body's space after the step, so the next step can start from them
	void StoreImpulses();

private:
	struct PointConstraint
	{
		ConstraintAxis normal;
		ConstraintAxis tangents[2];

		// Note: The point on each body, in its space and from its centroid. The two move apart as the overlap shrinks
		Vec3 onFirst;
		Vec3 onSecond;

		float hitSpeed = 0.0f;

		// Note: Whether it pushed in any substep, as a hit can end before the last one
		bool bPushed = false;
	};

	struct ContactConstraint
	{
		Contact*    contact = nullptr;
		SolverBody* first   = nullptr;
		SolverBody* second  = nullptr;

		// Note: Also along the world's axes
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

	// Note: Negative when the bodies are apart
	static float GetDepth( const ContactConstraint& constraint, u32 pointIndex );

	std::vector<ContactConstraint> m_Constraints;
	float                          m_SubstepTime = 0.0f;
};
