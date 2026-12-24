#include "testAsserts.h"

#include <gtest/gtest.h>

#include <core/math/topology/quad.h>
#include <core/math/vectorTransforms.h>

#include <math.h>
#include <set>
#include <utility>

namespace
{
// Note: Is 2 wide and 3 tall, with the vertices in the order of the drawing in quad.cpp
const Vec3 kVertices[QuadTopology::kVertexCount] = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 2.0f, 3.0f, 0.0f ), Vec3( 0.0f, 3.0f, 0.0f ) };
} // namespace

TEST( QuadTopologyTests, VerticesGoRoundTheQuadAsDrawn )
{
	Vec3 vertices[QuadTopology::kVertexCount];
	QuadTopology::GetVertices( Vec2( 0.0f, 0.0f ), Vec2( 2.0f, 3.0f ), vertices );
	for( u32 i = 0; i < QuadTopology::kVertexCount; ++i )
	{
		EXPECT_TRUE( vertices[i] == kVertices[i] ) << i;
	}
}

TEST( QuadTopologyTests, EachEdgeRunsAlongOneAxisAndEachVertexHasTwo )
{
	std::set<std::pair<u32, u32>> edges;
	u32                           edgesAtVertex[QuadTopology::kVertexCount] = {};
	for( const auto& edge : QuadTopology::kEdges )
	{
		const Vec3 along     = kVertices[edge[1]] - kVertices[edge[0]];
		const int  axesMoved = ( along.x != 0.0f ) + ( along.y != 0.0f ) + ( along.z != 0.0f );
		EXPECT_EQ( axesMoved, 1 ) << edge[0] << " to " << edge[1];

		edges.insert( { std::min( edge[0], edge[1] ), std::max( edge[0], edge[1] ) } );
		++edgesAtVertex[edge[0]];
		++edgesAtVertex[edge[1]];
	}

	EXPECT_EQ( edges.size(), QuadTopology::kEdgeCount );
	for( const u32 count : edgesAtVertex )
	{
		EXPECT_EQ( count, 2u );
	}
}

TEST( QuadTopologyTests, TrianglesFaceTheFrontAndCoverTheQuad )
{
	float area = 0.0f;
	for( const auto& triangle : QuadTopology::kTriangles )
	{
		const Vec3 a      = kVertices[triangle[0]];
		const Vec3 normal = Cross( kVertices[triangle[1]] - a, kVertices[triangle[2]] - a );
		EXPECT_GT( normal.z, 0.0f ) << triangle[0] << ", " << triangle[1] << ", " << triangle[2];

		area += normal.Length() * 0.5f;
	}
	EXPECT_NEAR( area, 6.0f, 1e-5f );
}
