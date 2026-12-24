#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

struct RigidTransform;

// The straight line from a to b
struct Segment
{
	Segment() = default;

	explicit Segment( const Vec3& _a, const Vec3& _b )
	    : a( _a ), b( _b )
	{
	}

	Vec3 a;
	Vec3 b;

	// Note: Goes from a at 0 to b at 1
	Vec3  GetPoint( float t ) const { return a + ( b - a ) * Scalar( t ); }
	float GetLength() const { return a.Distance( b ); }
	float GetLengthSq() const { return a.DistanceSq( b ); }

	Segment Transformed( const Matrix44& matrix ) const;
	Segment Transformed( const RigidTransform& transform ) const;
};
