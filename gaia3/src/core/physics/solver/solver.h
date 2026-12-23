#pragma once

#include <core/math/vector.h>
#include <core/physics/solver/contactConstraintSolver.h>
#include <core/physics/solver/jointConstraintSolver.h>
#include <core/physics/solver/solverBody.h>
#include <core/system/types.h>

#include <vector>

class Joint;
class RigidBody;

struct SolverSettings
{
	// Note: More hold taller stacks and heavier weights, and cost more
	u32 substeps = 4;

	// Note: In each substep. With a single one, a body landing on several corners at once stops unevenly and tips in
	u32 pushIterations = 2;

	// Note: In each substep, to take back the speed that pushing out gave. A single one leaves a twentieth of it, enough for
	// bodies to drift apart
	u32 relaxIterations = 2;

	// Note: Starts from the last impulses, so a stack at rest is nearly solved already
	bool bWarmStart = true;
};

// Moves bodies while keeping what limits them, by sequential impulses. Each limit is solved alone, pushing just enough to
// hold it. A step moves the bodies in several substeps, and solving each one from the impulses of the last settles all the
// limits together
class Solver
{
public:
	const SolverSettings& GetSettings() const { return m_Settings; }
	void                  SetSettings( const SolverSettings& settings );

	// Note: For one island, with every body of its actors. It moves those bodies, and the others that its contacts and joints have only
	// push or hold, as they can be in several. The contacts are those of where the bodies are now, and are left with what the last
	// substep pushed with
	void Step( const std::vector<RigidBody*>& bodies, const std::vector<Contact*>& contacts, const std::vector<Joint*>& joints, const Vec3& gravity, float stepTime );

private:
	// Note: More than the settings say when something with joints turns very fast
	u32 FindSubsteps( float stepTime ) const;

	void AddBody( RigidBody* body );
	bool HasBody( const RigidBody* body ) const;

	// Note: Once all of them are added. The world for a null one
	SolverBody* GetBody( const RigidBody* body );

	void Substep( const Vec3& gravity, float substepTime );

	SolverSettings m_Settings;

	// Note: Those of the island, and what the solver moves of each
	std::vector<RigidBody*>    m_Bodies;
	std::vector<SolverBody>    m_SolverBodies;
	std::vector<SolverContact> m_Contacts;
	std::vector<SolverJoint>   m_Joints;
	SolverBody                 m_World;

	// Note: Where its first body's actor is at the start, so it doesn't move during the step
	Vec3 m_Origin;

	JointConstraintSolver   m_JointConstraintSolver;
	ContactConstraintSolver m_ContactConstraintSolver;
};
