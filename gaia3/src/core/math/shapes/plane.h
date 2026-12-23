#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

// Note: The points p with Dot( normal, p ) equal to distance. The normal is unit length and points to the front
struct Plane
{
	Plane() = default;

	// Note: The normal is normalized and the distance with it, asserts the normal isn't 0
	explicit Plane( const Vec3& _normal, float _distance );

	// Note: Asserts the normal isn't 0
	static Plane FromPointAndNormal( const Vec3& point, const Vec3& normal ) { return Plane( normal, normal.Dot( point ) ); }

	// Note: Facing the side the points turn counterclockwise from, asserts they aren't in line
	static Plane FromPoints( const Vec3& a, const Vec3& b, const Vec3& c );

	Vec3  normal   = Vec3::V_Up;
	float distance = 0.0f;

	// Note: Positive in front, negative behind
	float GetSignedDistance( const Vec3& point ) const { return normal.Dot( point ) - distance; }

	// Note: Asserts the matrix doesn't flatten space
	Plane Transformed( const Matrix44& matrix ) const;

	bool operator==( const Plane& rhs ) const = default;
};
