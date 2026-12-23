#pragma once

#include <core/math/vector.h>

class SolverBody;

// A direction to push two bodies apart along, at one point, or an axis to turn them apart around
struct ConstraintAxis
{
	ConstraintAxis() = default;

	// Note: The point from the centroid of each one, along the world's axes
	ConstraintAxis( const SolverBody& first, const SolverBody& second, const Vec3& fromFirst, const Vec3& fromSecond, const Vec3& direction );

	// Note: Its speed is how fast the second turns around axis from the first.
	static ConstraintAxis MakeTurn( const SolverBody& first, const SolverBody& second, const Vec3& axis );

	// Note: How fast the second leaves the first
	float GetSpeed( const SolverBody& first, const SolverBody& second ) const;
	void  Push( SolverBody& first, SolverBody& second, float impulse ) const;

	// Note: Zero for a turn
	Vec3 direction;

	// Note: The turn an impulse gives each, and how much each one's velocity changes by it
	Vec3 firstTorque;
	Vec3 secondTorque;
	Vec3 firstTurn;
	Vec3 secondTurn;

	// Note: The impulse that changes the speed by one, 0 when none can
	float mass = 0.0f;
};
