#pragma once

#include <core/math/vector.h>

class SolverBody;

// A direction to push two bodies apart at one point, or an axis to turn them apart around
struct ConstraintAxis
{
	ConstraintAxis() = default;

	// Note: Takes the point measured from the centroid of each body, along the world's axes
	ConstraintAxis( const SolverBody& first, const SolverBody& second, const Vec3& fromFirst, const Vec3& fromSecond, const Vec3& direction );

	// Note: For a turn, the speed is how fast the second turns around the axis, relative to the first
	static ConstraintAxis MakeTurn( const SolverBody& first, const SolverBody& second, const Vec3& axis );

	// Note: How fast the second moves away from the first
	float GetSpeed( const SolverBody& first, const SolverBody& second ) const;
	void  Push( SolverBody& first, SolverBody& second, float impulse ) const;

	// Note: Zero when it is a turn
	Vec3 direction;

	// Note: How much an impulse of 1 turns each body, and how much that changes its angular velocity
	Vec3 firstTorque;
	Vec3 secondTorque;
	Vec3 firstTurn;
	Vec3 secondTurn;

	// Note: The impulse that changes the speed by 1, or 0 when nothing can change it
	float mass = 0.0f;
};
