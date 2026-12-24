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
	// Note: More substeps hold taller stacks and heavier weights, but cost more
	u32 substeps = 4;

	// Note: Per substep. With only one, a body that lands on several corners at once stops unevenly and tips
	u32 pushIterations = 2;

	// Note: Per substep. They remove the speed added by pushing out of overlaps. With only one, a twentieth stays and the bodies drift apart
	u32 relaxIterations = 2;

	// Note: Starts from the last impulses, so a stack at rest is almost solved from the start
	bool bWarmStart = true;
};

// Moves bodies and keeps their contacts and joints, with sequential impulses. Each contact and joint is solved alone, with just the push it
// needs. A step has several substeps, and each one starts from the impulses of the last, which makes all of them agree
class Solver
{
public:
	const SolverSettings& GetSettings() const { return m_Settings; }
	void                  SetSettings( const SolverSettings& settings );

	// Note: Solves one island. bodies has all the bodies of its actors, and those are moved. The other bodies in its contacts and joints only
	// push or hold, as they can be in several islands. The contacts have to be up to date, and get the impulses of the last substep
	void Step( const std::vector<RigidBody*>& bodies, const std::vector<Contact*>& contacts, const std::vector<Joint*>& joints, const Vec3& gravity, float stepTime );

private:
	// Note: Gives more than the settings when something with joints turns very fast
	u32 FindSubsteps( float stepTime ) const;

	void AddBody( RigidBody* body );
	bool HasBody( const RigidBody* body ) const;

	// Note: Call it once all the bodies are added. Null gives the world
	SolverBody* GetBody( const RigidBody* body );

	void Substep( const Vec3& gravity, float substepTime );

	SolverSettings m_Settings;

	// Note: The island's bodies, contacts and joints, and the solver's copy of each body
	std::vector<RigidBody*>    m_Bodies;
	std::vector<SolverBody>    m_SolverBodies;
	std::vector<SolverContact> m_Contacts;
	std::vector<SolverJoint>   m_Joints;
	SolverBody                 m_World;

	// Note: Where the actor of the first body starts. It doesn't move during the step
	Vec3 m_Origin;

	JointConstraintSolver   m_JointConstraintSolver;
	ContactConstraintSolver m_ContactConstraintSolver;
};
