#include "polytope.h"

#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>

#include <algorithm>
#include <cfloat>

Polytope::Polytope( const OrientedBox& box )
{
	box.GetCorners( vertices );
	vertexCount = BoxTopology::kVertexCount;

	// Note: In BoxTopology's order, min z, max z, min x, max x, min y, max y
	constexpr int kFaceAxes[BoxTopology::kFaceCount] = { 2, 2, 0, 0, 1, 1 };
	faceCount                                        = BoxTopology::kFaceCount;
	for( u32 i = 0; i < faceCount; ++i )
	{
		const Vec3 axis      = box.axes[kFaceAxes[i]];
		faces[i].normal      = i % 2 == 0 ? -axis : axis;
		faces[i].cornerCount = 4;
		std::copy_n( BoxTopology::kQuads[i], 4, faces[i].corners );
	}

	// Note: And its edges go x, y, x, y around both z faces, then the four along z
	edgeCount = BoxTopology::kEdgeCount;
	for( u32 i = 0; i < edgeCount; ++i )
	{
		edges[i] = { BoxTopology::kEdges[i][0], BoxTopology::kEdges[i][1], i < 8 ? i % 2 : 2 };
	}

	directionCount = 3;
	for( int axis = 0; axis < 3; ++axis )
	{
		directions[axis] = box.axes[axis];
	}
}

Polytope::Polytope( const Triangle& triangle )
{
	vertices[0] = triangle.a;
	vertices[1] = triangle.b;
	vertices[2] = triangle.c;
	vertexCount = 3;

	faces[0]  = { triangle.GetNormal(), { 0, 1, 2 }, 3 };
	faceCount = 1;
	bOneSided = true;

	edgeCount      = 3;
	directionCount = 3;
	for( u32 i = 0; i < 3; ++i )
	{
		edges[i]      = { i, ( i + 1 ) % 3, i };
		directions[i] = NormalizeSafe( vertices[( i + 1 ) % 3] - vertices[i] );
	}
}

Polytope::Polytope( const Segment& segment )
{
	vertices[0] = segment.a;
	vertices[1] = segment.b;
	vertexCount = 2;

	directions[0] = NormalizeSafe( segment.b - segment.a );
	if( directions[0] != Vec3::V_Zero )
	{
		edges[0]       = { 0, 1, 0 };
		edgeCount      = 1;
		directionCount = 1;
	}
}

u32 Polytope::GetFaceToward( const Vec3& direction ) const
{
	u32 toward = 0;
	for( u32 i = 1; i < faceCount; ++i )
	{
		toward = faces[i].normal.Dot( direction ) > faces[toward].normal.Dot( direction ) ? i : toward;
	}
	return toward;
}

float Polytope::GetReach( const Vec3& direction ) const
{
	float reach = -FLT_MAX;
	for( u32 i = 0; i < vertexCount; ++i )
	{
		reach = Max( reach, vertices[i].Dot( direction ) );
	}
	return reach;
}

ShapeFace MakeShapeFace( const Polytope& polytope, u32 face )
{
	const Polytope::Face& polytopeFace = polytope.faces[face];

	ShapeFace shapeFace{ {}, polytopeFace.normal, face };
	shapeFace.corners.reserve( polytopeFace.cornerCount );
	for( u32 i = 0; i < polytopeFace.cornerCount; ++i )
	{
		shapeFace.corners.push_back( polytope.GetCorner( polytopeFace, i ) );
	}
	return shapeFace;
}
