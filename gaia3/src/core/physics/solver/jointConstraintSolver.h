#pragma once

#include <core/physics/solver/constraintSpring.h>
#include <core/physics/solver/pointHold.h>
#include <core/physics/solver/turnFriction.h>
#include <core/system/types.h>

#include <vector>

class Joint;
class SolverBody;
struct JointLimit;

// A joint of an island, with its two solver bodies
struct SolverJoint
{
	Joint*      joint  = nullptr;
	SolverBody* first  = nullptr;
	SolverBody* second = nullptr;
};

// The part of the Solver that holds joined bodies together. It only uses the limits of each joint
class JointConstraintSolver
{
public:
	// Note: The joints can't move in memory until the step ends
	void Prepare( const std::vector<SolverJoint>& joints, float substepTime );

	// Note: Updates the limits for where the bodies are, and starts from the last impulses or from none
	void StartSubstep( bool bWarmStart );

	// Note: One pass over all the joints. With bPushBack it also moves the bodies back to where they should be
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

	// Note: distance is how far something is from where it should be
	ConstraintSpring MakeSpring( float distance ) const;

	void SolvePoint( const JointConstraint& constraint, bool bPushBack ) const;
	void SolveMotor( const JointConstraint& constraint, JointLimit& motor ) const;
	void SolveLimit( const JointConstraint& constraint, JointLimit& limit, bool bPushBack ) const;

	std::vector<JointConstraint> m_Constraints;
	float                        m_SubstepTime = 0.0f;
};
