#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

struct RigidTransform;

struct Sphere
{
	Sphere() = default;

	explicit Sphere( const Vec3& _center, float _radius )
	    : center( _center ), radius( _radius )
	{
	}

	Vec3  center;
	float radius = 0.0f;

	// Note: The radius grows by the matrix's largest stretch, so it always holds the transformed sphere
	Sphere Transformed( const Matrix44& matrix ) const;
	Sphere Transformed( const RigidTransform& transform ) const;
};
