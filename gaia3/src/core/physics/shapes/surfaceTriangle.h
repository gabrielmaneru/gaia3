#pragma once

#include <core/math/shapes/triangle.h>
#include <core/math/vector.h>
#include <core/system/types.h>

// How a triangle meets the one across its edge, seen from outside
enum class SurfaceEdge : u8
{
	Convex, // Sticks out, or has nothing across
	Flat,
	Concave
};

// One of the triangles of a surface to collide with, solid only from the side it faces
struct SurfaceTriangle
{
	Triangle triangle;

	// Note: Its number in the surface
	u32 number = 0;

	// Note: Each from a corner to the next one
	SurfaceEdge edges[3] = {};

	// Note: Of its edge or corner that reaches the farthest along direction. A corner is convex when either edge there is
	SurfaceEdge GetFarthestEdge( const Vec3& direction ) const;
};
