#pragma once

#include <core/physics/solver/constraintAxis.h>

class SolverBody;

// Slows down how two bodies turn against each other around any axis, up to a maximum impulse
class TurnFriction
{
public:
	// Note: Uses where both bodies are now. It does nothing until this is called
	void Prepare( const SolverBody& first, const SolverBody& second );

	// Note: impulse is the total so far on the second body. The first gets the opposite
	void WarmStart( SolverBody& first, SolverBody& second, const Vec3& impulse ) const;
	void Solve( SolverBody& first, SolverBody& second, float maxImpulse, Vec3& impulse ) const;

private:
	// Note: Around the world's axes
	ConstraintAxis m_Axes[3];
};
