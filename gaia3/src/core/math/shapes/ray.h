#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

struct RigidTransform;

// Note: From origin along a unit direction, without end
struct Ray
{
	Ray() = default;

	// Note: The direction is normalized, asserts it isn't 0
	explicit Ray( const Vec3& _origin, const Vec3& _direction );

	Vec3 origin;
	Vec3 direction = Vec3::V_Front;

	Vec3 GetPoint( float distance ) const { return origin + direction * Scalar( distance ); }

	// Note: The direction stays unit length, so distances along the ray change under scale
	Ray Transformed( const Matrix44& matrix ) const;
	Ray Transformed( const RigidTransform& transform ) const;
};
