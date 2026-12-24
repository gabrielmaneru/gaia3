#pragma once

#include <core/math/vector.h>
#include <core/system/types.h>

// Which vertices of a quad make its edges and triangles. Its front looks to +Z. quad.cpp has a drawing with their numbers
class QuadTopology
{
public:
	QuadTopology() = delete;

	static constexpr u32 kVertexCount   = 4;
	static constexpr u32 kEdgeCount     = 4;
	static constexpr u32 kTriangleCount = 2;

	// Note: The vertices of a rectangle in that order, on the plane z = 0
	static void GetVertices( const Vec2& min, const Vec2& max, Vec3 outVertices[kVertexCount] );

	// Note: In order around the quad
	static const u32 kEdges[kEdgeCount][2];

	// Note: Counterclockwise seen from the front, OpenGL's default front
	static const u32 kTriangles[kTriangleCount][3];
};
