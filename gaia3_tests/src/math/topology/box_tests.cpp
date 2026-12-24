#include "testAsserts.h"

#include <gtest/gtest.h>

#include <core/math/boundingBox.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>

#include <math.h>
#include <set>
#include <utility>

namespace
{
// Note: The sides are 1, 2 and 3, so a wrong vertex gives a wrong length or area
BoundingBox MakeBox()
{
	BoundingBox box;
	box.Add( Vec3( 0.0f, 0.0f, 0.0f ) );
	box.Add( Vec3( 1.0f, 2.0f, 3.0f ) );
	return box;
}
} // namespace

TEST( BoxTopologyTests, VerticesGoRoundTheMinZFaceThenTheMaxZFace )
{
	const Vec3 min( -1.0f, -2.0f, -3.0f );
	const Vec3 max( 1.0f, 2.0f, 3.0f );

	Vec3 vertices[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( min, max, vertices );

	EXPECT_TRUE( vertices[0] == min );
	EXPECT_TRUE( vertices[6] == max );
	for( int i = 0; i < 4; ++i )
	{
		EXPECT_FLOAT_EQ( vertices[i].z, -3.0f );
		EXPECT_FLOAT_EQ( vertices[i + 4].z, 3.0f );
		EXPECT_FLOAT_EQ( vertices[i].x, vertices[i + 4].x );
		EXPECT_FLOAT_EQ( vertices[i].y, vertices[i + 4].y );
	}
}

TEST( BoxTopologyTests, EachEdgeRunsAlongOneAxisAndEachVertexHasThree )
{
	const BoundingBox box = MakeBox();
	Vec3              vertices[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( box.min, box.max, vertices );

	std::set<std::pair<u32, u32>> edges;
	u32                           edgesAtVertex[BoxTopology::kVertexCount] = {};
	for( const auto& edge : BoxTopology::kEdges )
	{
		const Vec3 along     = vertices[edge[1]] - vertices[edge[0]];
		const int  axesMoved = ( along.x != 0.0f ) + ( along.y != 0.0f ) + ( along.z != 0.0f );
		EXPECT_EQ( axesMoved, 1 ) << edge[0] << " to " << edge[1];

		edges.insert( { std::min( edge[0], edge[1] ), std::max( edge[0], edge[1] ) } );
		++edgesAtVertex[edge[0]];
		++edgesAtVertex[edge[1]];
	}

	EXPECT_EQ( edges.size(), BoxTopology::kEdgeCount );
	for( const u32 count : edgesAtVertex )
	{
		EXPECT_EQ( count, 3u );
	}
}

TEST( BoxTopologyTests, TrianglesFaceOutwardAndCoverTheSurface )
{
	const BoundingBox box = MakeBox();
	Vec3              vertices[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( box.min, box.max, vertices );

	float area = 0.0f;
	for( const auto& triangle : BoxTopology::kTriangles )
	{
		const Vec3 a      = vertices[triangle[0]];
		const Vec3 normal = Cross( vertices[triangle[1]] - a, vertices[triangle[2]] - a );
		const Vec3 center = ( a + vertices[triangle[1]] + vertices[triangle[2]] ) * Scalar( 1.0f / 3.0f );
		EXPECT_GT( Dot( normal, center - box.GetCenter() ), 0.0f ) << triangle[0] << ", " << triangle[1] << ", " << triangle[2];

		area += normal.Length() * 0.5f;
	}

	// Note: 2 * ( 1 * 2 + 2 * 3 + 1 * 3 )
	EXPECT_NEAR( area, 22.0f, 1e-4f );
}

TEST( BoxTopologyTests, EachQuadIsAFaceItsTwoTrianglesFanFrom )
{
	const BoundingBox box = MakeBox();
	Vec3              vertices[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( box.min, box.max, vertices );

	for( u32 face = 0; face < BoxTopology::kFaceCount; ++face )
	{
		const u32( &quad )[4] = BoxTopology::kQuads[face];
		const u32 fan[2][3]   = { { quad[0], quad[1], quad[2] }, { quad[0], quad[2], quad[3] } };
		for( u32 i = 0; i < 2; ++i )
		{
			for( u32 k = 0; k < 3; ++k )
			{
				EXPECT_EQ( BoxTopology::kTriangles[face * 2 + i][k], fan[i][k] ) << "face " << face;
			}
		}

		// Note: Each face is flat, with its four corners on one side of the box
		const Vec3 normal = Cross( vertices[quad[1]] - vertices[quad[0]], vertices[quad[2]] - vertices[quad[0]] );
		EXPECT_NEAR( Dot( normal, vertices[quad[3]] - vertices[quad[0]] ), 0.0f, 1e-5f ) << "face " << face;
	}
}
