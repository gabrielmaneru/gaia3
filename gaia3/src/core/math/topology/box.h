#pragma once

#include <core/math/vector.h>
#include <core/system/types.h>

// Which vertices of a box make its edges and faces, numbered as drawn in box.cpp
class BoxTopology
{
public:
	BoxTopology() = delete;

	static constexpr u32 kVertexCount   = 8;
	static constexpr u32 kEdgeCount     = 12;
	static constexpr u32 kFaceCount     = 6;
	static constexpr u32 kTriangleCount = 12;

	// Note: An axis-aligned box's vertices in that numbering, like a BoundingBox's from its min and max
	static void GetVertices( const Vec3& min, const Vec3& max, Vec3 outVertices[kVertexCount] );

	// Note: The min z face's four, the max z face's four, then the four along z, an edge's direction means nothing
	static const u32 kEdges[kEdgeCount][2];

	// Note: One per face, min z, max z, min x, max x, min y, max y, CCW seen from outside, OpenGL's default front
	static const u32 kQuads[kFaceCount][4];

	// Note: Each quad's fan from its first vertex, two per face in the same order
	static const u32 kTriangles[kTriangleCount][3];
};
