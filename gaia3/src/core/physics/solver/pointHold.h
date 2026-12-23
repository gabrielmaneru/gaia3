#pragma once

#include <core/math/matrix.h>
#include <core/physics/solver/constraintAxis.h>

class SolverBody;
struct ConstraintSpring;

// Holds a point of two bodies together, in every direction at once. One direction after the other would need many passes, as
// pushing a body far from its center along one also moves the point along the others
class PointHold
{
public:
	// Note: For where the point of each is now from its centroid, and the stretch from the first's to the second's, along the world's axes
	void Prepare( const SolverBody& first, const SolverBody& second, const Vec3& fromFirst, const Vec3& fromSecond, const Vec3& stretch );

	const Vec3& GetStretch() const { return m_Stretch; }

	// Note: The impulse is what it pushed the second body with so far, and the first the other way
	void WarmStart( SolverBody& first, SolverBody& second, const Vec3& impulse ) const;

	// Note: Until the second leaves the first at that speed, as hard as the spring says
	void Solve( SolverBody& first, SolverBody& second, const Vec3& speed, const ConstraintSpring& spring, Vec3& impulse ) const;

private:
	// Note: Along the world's axes
	ConstraintAxis m_Axes[3];

	// Note: The impulse that changes the speed by one along each axis
	Matrix33 m_Mass;
	Vec3     m_Stretch;
};
