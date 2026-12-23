#pragma once

#include <core/math/matrix.h>
#include <core/math/shapes/plane.h>
#include <core/math/vector.h>
#include <core/system/types.h>

// Note: What a camera sees, inside six planes that face inward
struct Frustum
{
	static constexpr u32 kPlaneCount  = 6;
	static constexpr u32 kCornerCount = 8;

	// Note: The cube from -1 to 1, as seen by an identity view projection
	Frustum()
	    : Frustum( Matrix44() )
	{
	}

	// Note: Gribb and Hartmann's planes for OpenGL's clip space, z from -w to w. Asserts the matrix is invertible,
	// as the corners need its inverse
	explicit Frustum( const Matrix44& viewProjection );

	Plane planes[kPlaneCount];

	// Note: Numbered like a BoundingBox's, the near face as its min z face, see BoxTopology
	Vec3 corners[kCornerCount];

	const Plane& GetLeft() const { return planes[0]; }
	const Plane& GetRight() const { return planes[1]; }
	const Plane& GetDown() const { return planes[2]; }
	const Plane& GetUp() const { return planes[3]; }
	const Plane& GetNear() const { return planes[4]; }
	const Plane& GetFar() const { return planes[5]; }

	// Note: Asserts the matrix doesn't flatten space
	Frustum Transformed( const Matrix44& matrix ) const;
};
