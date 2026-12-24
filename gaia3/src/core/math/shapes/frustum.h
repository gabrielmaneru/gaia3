#pragma once

#include <core/math/matrix.h>
#include <core/math/shapes/plane.h>
#include <core/math/vector.h>
#include <core/system/types.h>

// What a camera sees: the space inside six planes that face inward
struct Frustum
{
	static constexpr u32 kPlaneCount  = 6;
	static constexpr u32 kCornerCount = 8;

	// Note: The cube from -1 to 1, which is what an identity matrix sees
	Frustum()
	    : Frustum( Matrix44() )
	{
	}

	// Note: Gribb and Hartmann's method for OpenGL's clip space, where z goes from -w to w. Asserts that the matrix is invertible, as the
	// corners need its inverse
	explicit Frustum( const Matrix44& viewProjection );

	Plane planes[kPlaneCount];

	// Note: In the order of BoxTopology, with the near face as the min z face
	Vec3 corners[kCornerCount];

	const Plane& GetLeft() const { return planes[0]; }
	const Plane& GetRight() const { return planes[1]; }
	const Plane& GetDown() const { return planes[2]; }
	const Plane& GetUp() const { return planes[3]; }
	const Plane& GetNear() const { return planes[4]; }
	const Plane& GetFar() const { return planes[5]; }

	// Note: Asserts that the matrix is invertible
	Frustum Transformed( const Matrix44& matrix ) const;
};
