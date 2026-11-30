#include "quad.h"

// 0 to 3 go round the quad from min, along x first, CCW seen from the front, like a box's min z face. Seen from the
// front, with y up and z towards the viewer:
//
//      3 -------- 2         y
//      |          |         |
//      |          |         o -- x
//      |          |
//      0 -------- 1
//

void QuadTopology::GetVertices( const Vec2& min, const Vec2& max, Vec3 outVertices[kVertexCount] )
{
	outVertices[0] = Vec3( min.x, min.y, 0.0f );
	outVertices[1] = Vec3( max.x, min.y, 0.0f );
	outVertices[2] = Vec3( max.x, max.y, 0.0f );
	outVertices[3] = Vec3( min.x, max.y, 0.0f );
}

// clang-format off
const u32 QuadTopology::kEdges[kEdgeCount][2] = {
    { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 },
};

const u32 QuadTopology::kTriangles[kTriangleCount][3] = {
    { 0, 1, 2 }, { 0, 2, 3 },
};
// clang-format on
