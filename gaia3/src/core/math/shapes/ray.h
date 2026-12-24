#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

struct RigidTransform;

// A line without end from origin along a direction of length 1
struct Ray
{
	Ray() = default;

	// Note: Normalizes the direction. Asserts that it isn't 0
	explicit Ray( const Vec3& _origin, const Vec3& _direction );

	Vec3 origin;
	Vec3 direction = Vec3::V_Front;

	Vec3 GetPoint( float distance ) const { return origin + direction * Scalar( distance ); }

	// Note: The direction keeps length 1, so with a scale the distances along the ray change
	Ray Transformed( const Matrix44& matrix ) const;
	Ray Transformed( const RigidTransform& transform ) const;
};
