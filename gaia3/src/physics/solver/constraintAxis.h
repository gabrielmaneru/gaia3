#pragma once

#include <math/vector.h>

class RigidBody;

// A direction to push two bodies apart along, at one point
struct ConstraintAxis
{
	ConstraintAxis() = default;
	ConstraintAxis( const RigidBody& first, const RigidBody& second, const Vec3& point, const Vec3& direction );

	// Note: How fast the second leaves the first
	float GetSpeed( const RigidBody& first, const RigidBody& second ) const;
	void  Push( RigidBody& first, RigidBody& second, float impulse ) const;

	Vec3 direction;

	// Note: The turn an impulse gives each, and how much each one's velocity changes by it
	Vec3 firstTorque;
	Vec3 secondTorque;
	Vec3 firstTurn;
	Vec3 secondTurn;

	// Note: The impulse that changes the speed by one
	float mass = 0.0f;
};
