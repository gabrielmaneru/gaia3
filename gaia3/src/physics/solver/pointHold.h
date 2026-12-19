#pragma once

#include <math/matrix.h>
#include <physics/solver/constraintAxis.h>

class RigidBody;
struct ConstraintSpring;

// Holds a point of two bodies together, in every direction at once. One direction after the other would need many passes, as
// pushing a body far from its center along one also moves the point along the others
class PointHold
{
public:
	// Note: For where the point of each is now, in the world
	void Prepare( const RigidBody& first, const RigidBody& second, const Vec3& onFirst, const Vec3& onSecond );

	// Note: From the first's point to the second's
	const Vec3& GetStretch() const { return m_Stretch; }

	// Note: The impulse is what it pushed the second body with so far, and the first the other way
	void WarmStart( RigidBody& first, RigidBody& second, const Vec3& impulse ) const;

	// Note: Until the second leaves the first at that speed, as hard as the spring says
	void Solve( RigidBody& first, RigidBody& second, const Vec3& speed, const ConstraintSpring& spring, Vec3& impulse ) const;

private:
	// Note: Along the world's axes
	ConstraintAxis m_Axes[3];

	// Note: The impulse that changes the speed by one along each axis
	Matrix33 m_Mass;
	Vec3     m_Stretch;
};
