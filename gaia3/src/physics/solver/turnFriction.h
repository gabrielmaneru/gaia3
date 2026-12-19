#pragma once

#include <physics/solver/constraintAxis.h>

class RigidBody;

// Holds two bodies from turning against each other around any axis, up to some impulse
class TurnFriction
{
public:
	// Note: For where both are now. Until then it does nothing
	void Prepare( const RigidBody& first, const RigidBody& second );

	// Note: The impulse is what it turned the second body with so far, and the first the other way
	void WarmStart( RigidBody& first, RigidBody& second, const Vec3& impulse ) const;
	void Solve( RigidBody& first, RigidBody& second, float maxImpulse, Vec3& impulse ) const;

private:
	// Note: Around the world's axes
	ConstraintAxis m_Axes[3];
};
