#pragma once

#include <core/types.h>
#include <physics/rigidBody.h>
#include <physics/solver/constraintSpring.h>
#include <physics/solver/pointHold.h>
#include <physics/solver/turnFriction.h>

#include <vector>

class Joint;
struct JointLimit;

// The Solver's part that holds joined bodies together. It only knows the limits of each joint
class JointConstraintSolver
{
public:
	// Note: The joints have to stay where they are until the step ends
	void Prepare( const std::vector<Joint*>& joints, float substepTime );

	// Note: Starts a substep, for where the bodies are now and from the impulses of the last one or from none
	void StartSubstep( bool bWarmStart );

	// Note: Once over every joint. bPushBack also takes them back to where they should be
	void Solve( bool bPushBack );

private:
	struct JointConstraint
	{
		Joint*       joint  = nullptr;
		RigidBody*   first  = nullptr;
		RigidBody*   second = nullptr;
		PointHold    point;
		TurnFriction friction;
	};

	// Note: The ground for the world or one that never moves
	RigidBody* GetMovingBody( RigidBody* body );

	// Note: The distance is how far something is from where it should be
	ConstraintSpring MakeSpring( float distance ) const;

	void SolvePoint( const JointConstraint& constraint, bool bPushBack ) const;
	void SolveMotor( const JointConstraint& constraint, JointLimit& motor ) const;
	void SolveLimit( const JointConstraint& constraint, JointLimit& limit, bool bPushBack ) const;

	std::vector<JointConstraint> m_Constraints;
	RigidBody                    m_Ground;
	float                        m_SubstepTime = 0.0f;
};
