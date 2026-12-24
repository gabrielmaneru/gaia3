#pragma once

#include <core/math/shapes/triangle.h>
#include <core/math/vector.h>
#include <core/system/types.h>

// How a triangle meets the next one across an edge, seen from outside
enum class SurfaceEdge : u8
{
	Convex, // Sticks out, or there is no triangle across
	Flat,
	Concave
};

// A triangle of a surface to collide with. Only its front is solid
struct SurfaceTriangle
{
	Triangle triangle;

	// Note: The index of the triangle in the surface
	u32 number = 0;

	// Note: Each edge goes from a corner to the next one
	SurfaceEdge edges[3] = {};

	// Note: The edge that is farthest along direction. A corner counts as Convex when either of its edges is
	SurfaceEdge GetFarthestEdge( const Vec3& direction ) const;
};
