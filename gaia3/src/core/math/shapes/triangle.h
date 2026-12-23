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

	// Note: Unit length, facing the side its corners turn counterclockwise from, zero for a triangle with no area
	Vec3  GetNormal() const;
	float GetArea() const;

	Triangle Transformed( const Matrix44& matrix ) const;
	Triangle Transformed( const RigidTransform& transform ) const;
};
