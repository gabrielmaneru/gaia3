#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

// The points p where Dot( normal, p ) equals distance. The normal has length 1 and points to the front
struct Plane
{
	Plane() = default;

	// Note: Divides both by the length of the normal. Asserts that it isn't 0
	explicit Plane( const Vec3& _normal, float _distance );

	// Note: Asserts the normal isn't 0
	static Plane FromPointAndNormal( const Vec3& point, const Vec3& normal ) { return Plane( normal, normal.Dot( point ) ); }

	// Note: The front is the side from which the points go counterclockwise. Asserts that they aren't on a line
	static Plane FromPoints( const Vec3& a, const Vec3& b, const Vec3& c );

	Vec3  normal   = Vec3::V_Up;
	float distance = 0.0f;

	// Note: Positive in front and negative behind
	float GetSignedDistance( const Vec3& point ) const { return normal.Dot( point ) - distance; }

	// Note: Asserts that the matrix is invertible
	Plane Transformed( const Matrix44& matrix ) const;

	bool operator==( const Plane& rhs ) const = default;
};
