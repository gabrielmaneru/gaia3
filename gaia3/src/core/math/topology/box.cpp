#include "box.h"

// The vertices 0 to 3 go around the min z face, starting from min and along x first. The vertices 4 to 7 do the same on the max z face, so
// i + 4 is in front of i. Seen with y up and z toward the viewer:
//
//         3 -------- 2
//        /|         /|
//       / |        / |
//      7 -------- 6  |        y
//      |  0 ------|- 1        |
//      | /        | /         o -- x
//      |/         |/         /
//      4 -------- 5         z
//

void BoxTopology::GetVertices( const Vec3& min, const Vec3& max, Vec3 outVertices[kVertexCount] )
{
	outVertices[0] = Vec3( min.x, min.y, min.z );
	outVertices[1] = Vec3( max.x, min.y, min.z );
	outVertices[2] = Vec3( max.x, max.y, min.z );
	outVertices[3] = Vec3( min.x, max.y, min.z );
	outVertices[4] = Vec3( min.x, min.y, max.z );
	outVertices[5] = Vec3( max.x, min.y, max.z );
	outVertices[6] = Vec3( max.x, max.y, max.z );
	outVertices[7] = Vec3( min.x, max.y, max.z );
}

// clang-format off
const u32 BoxTopology::kEdges[kEdgeCount][2] = {
    { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 },
    { 4, 5 }, { 5, 6 }, { 6, 7 }, { 7, 4 },
    { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 },
};

const u32 BoxTopology::kQuads[kFaceCount][4] = {
    { 0, 3, 2, 1 },
    { 4, 5, 6, 7 },
    { 0, 4, 7, 3 },
    { 1, 2, 6, 5 },
    { 0, 1, 5, 4 },
    { 3, 7, 6, 2 },
};

const u32 BoxTopology::kTriangles[kTriangleCount][3] = {
    { 0, 3, 2 }, { 0, 2, 1 },
    { 4, 5, 6 }, { 4, 6, 7 },
    { 0, 4, 7 }, { 0, 7, 3 },
    { 1, 2, 6 }, { 1, 6, 5 },
    { 0, 1, 5 }, { 0, 5, 4 },
    { 3, 7, 6 }, { 3, 6, 2 },
};
// clang-format on
