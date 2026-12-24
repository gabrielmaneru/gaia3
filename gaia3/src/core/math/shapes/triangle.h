#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

struct RigidTransform;

struct Triangle
{
	Triangle() = default;

	explicit Triangle( const Vec3& _a, const Vec3& _b, const Vec3& _c )
	    : a( _a ), b( _b ), c( _c )
	{
	}

	Vec3 a;
	Vec3 b;
	Vec3 c;

	// Note: Has length 1 and points to the side from which the corners go counterclockwise. Zero for a triangle without area
	Vec3  GetNormal() const;
	float GetArea() const;

	Triangle Transformed( const Matrix44& matrix ) const;
	Triangle Transformed( const RigidTransform& transform ) const;
};
