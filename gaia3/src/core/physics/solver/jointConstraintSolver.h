#pragma once

#include <core/physics/solver/constraintSpring.h>
#include <core/physics/solver/pointHold.h>
#include <core/physics/solver/turnFriction.h>
#include <core/system/types.h>

#include <vector>

class Joint;
class SolverBody;
struct JointLimit;

// One of an island, with its bodies there
struct SolverJoint
{
	Joint*      joint  = nullptr;
	SolverBody* first  = nullptr;
	SolverBody* second = nullptr;
};

// The Solver's part that holds joined bodies together. It only knows the limits of each joint
class JointConstraintSolver
{
public:
	// Note: They have to stay where they are until the step ends
	void Prepare( const std::vector<SolverJoint>& joints, float substepTime );

	// Note: Starts a substep, for where the bodies are now and from the impulses of the last one or from none
	void StartSubstep( bool bWarmStart );

	// Note: Once over every joint. bPushBack also takes them back to where they should be
	void Solve( bool bPushBack );

private:
	struct JointConstraint
	{
		Joint*       joint  = nullptr;
		SolverBody*  first  = nullptr;
		SolverBody*  second = nullptr;
		PointHold    point;
		TurnFriction friction;
	};

	// Note: The distance is how far something is from where it should be
	ConstraintSpring MakeSpring( float distance ) const;

	void SolvePoint( const JointConstraint& constraint, bool bPushBack ) const;
	void SolveMotor( const JointConstraint& constraint, JointLimit& motor ) const;
	void SolveLimit( const JointConstraint& constraint, JointLimit& limit, bool bPushBack ) const;

	std::vector<JointConstraint> m_Constraints;
	float                        m_SubstepTime = 0.0f;
};
