#pragma once

#include <core/math/matrix.h>
#include <core/physics/solver/constraintAxis.h>

class SolverBody;
struct ConstraintSpring;

// Holds a point of two bodies together, in all directions at once. One direction at a time would need many passes, as pushing far from a
// body's center also moves the point in the other directions
class PointHold
{
public:
	// Note: Takes each point from its body's centroid, and the stretch from the first point to the second, along the world's axes
	void Prepare( const SolverBody& first, const SolverBody& second, const Vec3& fromFirst, const Vec3& fromSecond, const Vec3& stretch );

	const Vec3& GetStretch() const { return m_Stretch; }

	// Note: impulse is the total so far on the second body. The first gets the opposite
	void WarmStart( SolverBody& first, SolverBody& second, const Vec3& impulse ) const;

	// Note: Makes the second leave the first at that speed, as hard as the spring says
	void Solve( SolverBody& first, SolverBody& second, const Vec3& speed, const ConstraintSpring& spring, Vec3& impulse ) const;

private:
	// Note: Along the world's axes
	ConstraintAxis m_Axes[3];

	// Note: The impulse that changes the speed by 1 along each axis
	Matrix33 m_Mass;
	Vec3     m_Stretch;
};
