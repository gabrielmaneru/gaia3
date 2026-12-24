#include "testHelpers.h"

#include <core/math/topology/box.h>
#include <core/math/topology/halfEdgeMesh.h>

#include <set>
#include <utility>
#include <vector>

namespace
{
std::vector<Vec3> MakeBoxCorners()
{
	std::vector<Vec3> corners( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( Vec3::V_Zero, Vec3::V_One, corners.data() );
	return corners;
}

std::vector<std::vector<u32>> MakeBoxFaces()
{
	std::vector<std::vector<u32>> faces;
	for( const auto& quad : BoxTopology::kQuads )
	{
		faces.push_back( { quad[0], quad[1], quad[2], quad[3] } );
	}
	return faces;
}
} // namespace

TEST( HalfEdgeMeshTests, ABoxHasItsCornersEdgesAndFaces )
{
	HalfEdgeMesh mesh;
	ASSERT_TRUE( mesh.Build( MakeBoxCorners(), MakeBoxFaces() ) );

	EXPECT_EQ( mesh.GetCornerCount(), 8u );
	EXPECT_EQ( mesh.GetEdgeCount(), 12u );
	EXPECT_EQ( mesh.GetFaceCount(), 6u );
}

TEST( HalfEdgeMeshTests, EveryTwinPointsBack )
{
	HalfEdgeMesh mesh;
	ASSERT_TRUE( mesh.Build( MakeBoxCorners(), MakeBoxFaces() ) );

	for( u32 i = 0; i < mesh.GetHalfEdgeCount(); ++i )
	{
		const HalfEdgeMesh::HalfEdge& halfEdge = mesh.GetHalfEdge( i );
		EXPECT_EQ( mesh.GetHalfEdge( halfEdge.twin ).twin, i );
		EXPECT_EQ( mesh.GetEndCorner( halfEdge.twin ), halfEdge.corner );
		EXPECT_NE( mesh.GetHalfEdge( halfEdge.twin ).face, halfEdge.face );
	}
}

TEST( HalfEdgeMeshTests, GoingAroundAFaceGivesItsCornersInOrder )
{
	HalfEdgeMesh                        mesh;
	const std::vector<std::vector<u32>> faces = MakeBoxFaces();
	ASSERT_TRUE( mesh.Build( MakeBoxCorners(), faces ) );

	for( u32 face = 0; face < mesh.GetFaceCount(); ++face )
	{
		EXPECT_EQ( mesh.GetFaceCorners( face ), faces[face] );
	}
}

TEST( HalfEdgeMeshTests, GoingAroundACornerGivesItsNeighbors )
{
	HalfEdgeMesh mesh;
	ASSERT_TRUE( mesh.Build( MakeBoxCorners(), MakeBoxFaces() ) );

	for( u32 corner = 0; corner < mesh.GetCornerCount(); ++corner )
	{
		std::set<u32> neighbors;
		mesh.VisitCorner( corner, [&]( u32 halfEdge ) {
			EXPECT_EQ( mesh.GetHalfEdge( halfEdge ).corner, corner );
			neighbors.insert( mesh.GetEndCorner( halfEdge ) );
		} );
		ASSERT_EQ( neighbors.size(), 3u );
		for( const u32 neighbor : neighbors )
		{
			EXPECT_FLOAT_EQ( mesh.GetCorner( corner ).Distance( mesh.GetCorner( neighbor ) ), 1.0f );
		}
	}
}

TEST( HalfEdgeMeshTests, WhatDoesNotCloseASolidIsRefused )
{
	HalfEdgeMesh mesh;

	std::vector<std::vector<u32>> open = MakeBoxFaces();
	open.pop_back();
	EXPECT_FALSE( mesh.Build( MakeBoxCorners(), open ) );
	EXPECT_TRUE( mesh.IsEmpty() );

	std::vector<std::vector<u32>> flipped = MakeBoxFaces();
	std::swap( flipped[0][0], flipped[0][2] );
	EXPECT_FALSE( mesh.Build( MakeBoxCorners(), flipped ) );

	std::vector<std::vector<u32>> outOfRange = MakeBoxFaces();
	outOfRange[0][0]                         = 20;
	EXPECT_FALSE( mesh.Build( MakeBoxCorners(), outOfRange ) );

	std::vector<std::vector<u32>> line = MakeBoxFaces();
	line.push_back( { 0, 1 } );
	EXPECT_FALSE( mesh.Build( MakeBoxCorners(), line ) );

	// Note: Adds a corner that no face uses
	std::vector<Vec3> corners = MakeBoxCorners();
	corners.push_back( Vec3::V_Zero );
	EXPECT_FALSE( mesh.Build( corners, MakeBoxFaces() ) );

	EXPECT_FALSE( mesh.Build( {}, {} ) );
}

TEST( HalfEdgeMeshTests, TwoSolidsAreRefused )
{
	std::vector<Vec3>             corners = MakeBoxCorners();
	std::vector<std::vector<u32>> faces   = MakeBoxFaces();
	for( const Vec3& corner : MakeBoxCorners() )
	{
		corners.push_back( corner + Vec3( 5.0f, 0.0f, 0.0f ) );
	}
	for( std::vector<u32> face : MakeBoxFaces() )
	{
		for( u32& corner : face )
		{
			corner += 8;
		}
		faces.push_back( face );
	}

	HalfEdgeMesh mesh;
	EXPECT_FALSE( mesh.Build( corners, faces ) );
}
