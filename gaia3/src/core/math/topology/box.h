#pragma once

#include <core/math/vector.h>
#include <core/system/types.h>

// Which vertices of a box make its edges and faces. box.cpp has a drawing with their numbers
class BoxTopology
{
public:
	BoxTopology() = delete;

	static constexpr u32 kVertexCount   = 8;
	static constexpr u32 kEdgeCount     = 12;
	static constexpr u32 kFaceCount     = 6;
	static constexpr u32 kTriangleCount = 12;

	// Note: The vertices of an axis aligned box, in that order
	static void GetVertices( const Vec3& min, const Vec3& max, Vec3 outVertices[kVertexCount] );

	// Note: The four of the min z face, the four of the max z face, and the four along z
	static const u32 kEdges[kEdgeCount][2];

	// Note: One for each face: min z, max z, min x, max x, min y, max y. Counterclockwise seen from outside, OpenGL's default front
	static const u32 kQuads[kFaceCount][4];

	// Note: Two for each face, from its first vertex and in the same order
	static const u32 kTriangles[kTriangleCount][3];
};
