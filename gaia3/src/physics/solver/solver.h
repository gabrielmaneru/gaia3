#pragma once

#include <core/types.h>
#include <math/vector.h>
#include <physics/solver/contactConstraintSolver.h>
#include <physics/solver/jointConstraintSolver.h>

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

	// Note: The contacts are those of where the bodies are now, and are left with what the last substep pushed with
	void Step( const std::vector<RigidBody*>& bodies, const std::vector<Joint*>& joints, std::vector<Contact>& contacts, const Vec3& gravity, float stepTime );

private:
	void Substep( const std::vector<RigidBody*>& bodies, const Vec3& gravity, float substepTime );

	SolverSettings          m_Settings;
	JointConstraintSolver   m_JointConstraintSolver;
	ContactConstraintSolver m_ContactConstraintSolver;
};
