#pragma once

#include <core/physics/solver/constraintAxis.h>

class SolverBody;

// Holds two bodies from turning against each other around any axis, up to some impulse
class TurnFriction
{
public:
	// Note: For where both are now. Until then it does nothing
	void Prepare( const SolverBody& first, const SolverBody& second );

	// Note: The impulse is what it turned the second body with so far, and the first the other way
	void WarmStart( SolverBody& first, SolverBody& second, const Vec3& impulse ) const;
	void Solve( SolverBody& first, SolverBody& second, float maxImpulse, Vec3& impulse ) const;

private:
	// Note: Around the world's axes
	ConstraintAxis m_Axes[3];
};
