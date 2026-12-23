#pragma once

#include <core/math/vector.h>
#include <core/system/types.h>

// Which vertices of a quad make its edges and triangles, its front facing +z, numbered as drawn in quad.cpp
class QuadTopology
{
public:
	QuadTopology() = delete;

	static constexpr u32 kVertexCount   = 4;
	static constexpr u32 kEdgeCount     = 4;
	static constexpr u32 kTriangleCount = 2;

	// Note: A rectangle's vertices in that numbering, on the z = 0 plane
	static void GetVertices( const Vec2& min, const Vec2& max, Vec3 outVertices[kVertexCount] );

	// Note: Round the quad, an edge's direction means nothing
	static const u32 kEdges[kEdgeCount][2];

	// Note: CCW seen from the front, OpenGL's default front
	static const u32 kTriangles[kTriangleCount][3];
};
