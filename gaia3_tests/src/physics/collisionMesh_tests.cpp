#include <physics/collisionMesh.h>

#include <gtest/gtest.h>

#include <set>
#include <vector>

namespace
{
// Note: Two triangles that share the edge from a to b, each with its own copy of both. The first faces up, and the
// second's far corner is at height
CollisionMesh MakePair( float height, const Vec3& scale = Vec3::V_One )
{
	const Vec3 a( 0.0f, 0.0f, 1.0f );
	const Vec3 b( 0.0f, 0.0f, -1.0f );
	return CollisionMesh( { a, b, Vec3( -2.0f, 0.0f, 0.0f ), b, a, Vec3( 2.0f, height, 0.0f ) }, { 0, 1, 2, 3, 4, 5 }, scale );
}
} // namespace

TEST( CollisionMeshTests, FindsHowTrianglesMeetThoughTheirVerticesRepeat )
{
	EXPECT_EQ( MakePair( 0.0f ).GetEdge( 0, 0 ), MeshEdge::Flat );
	EXPECT_EQ( MakePair( 1.0f ).GetEdge( 0, 0 ), MeshEdge::Concave );
	EXPECT_EQ( MakePair( 1.0f ).GetEdge( 1, 0 ), MeshEdge::Concave );
	EXPECT_EQ( MakePair( -1.0f ).GetEdge( 0, 0 ), MeshEdge::Convex );

	// Note: Nothing across
	EXPECT_EQ( MakePair( 0.0f ).GetEdge( 0, 1 ), MeshEdge::Convex );
	EXPECT_EQ( MakePair( 0.0f ).GetEdge( 1, 2 ), MeshEdge::Convex );
}

TEST( CollisionMeshTests, FindsTheEdgeFarthestAlongADirection )
{
	const CollisionMesh mesh = MakePair( 0.0f );
	EXPECT_EQ( mesh.GetFarthestEdge( 0, Vec3::V_Right ), MeshEdge::Flat );
	EXPECT_EQ( mesh.GetFarthestEdge( 0, Vec3( -1.0f, 0.0f, 0.5f ) ), MeshEdge::Convex );

	// Note: The corner where a flat edge and an outer one meet
	EXPECT_EQ( mesh.GetFarthestEdge( 0, Vec3::V_Back ), MeshEdge::Convex );
}

TEST( CollisionMeshTests, KeepsItsFrontWhateverTheScale )
{
	const CollisionMesh scaled = MakePair( 0.0f, Vec3( 2.0f, 1.0f, 3.0f ) );
	EXPECT_EQ( scaled.GetBounds().min, Vec3( -4.0f, 0.0f, -3.0f ) );
	EXPECT_EQ( scaled.GetBounds().max, Vec3( 4.0f, 0.0f, 3.0f ) );

	const CollisionMesh mirrored = MakePair( 0.0f, Vec3( -1.0f, 1.0f, 1.0f ) );
	EXPECT_EQ( mirrored.GetTriangle( 0 ).GetNormal(), MakePair( 0.0f ).GetTriangle( 0 ).GetNormal() );
	EXPECT_EQ( mirrored.GetFarthestEdge( 0, -Vec3::V_Right ), MeshEdge::Flat );
}

TEST( CollisionMeshTests, LeavesOutTrianglesWithoutArea )
{
	const CollisionMesh mesh( { Vec3::V_Zero, Vec3::V_Right, Vec3::V_Up }, { 0, 1, 2, 0, 1, 1 } );
	EXPECT_EQ( mesh.GetTriangleCount(), 1u );

	const CollisionMesh empty( {}, {} );
	EXPECT_EQ( empty.GetTriangleCount(), 0u );
	EXPECT_TRUE( empty.GetBounds().IsEmpty() );
	empty.Query( BoundingBox{ -Vec3::V_One, Vec3::V_One }, []( u32 ) { FAIL(); } );
}

TEST( CollisionMeshTests, FindsTheTrianglesInABox )
{
	std::set<u32> found;
	MakePair( 0.0f ).Query( BoundingBox{ Vec3( 0.5f, -0.1f, -0.1f ), Vec3( 1.0f, 0.1f, 0.1f ) }, [&found]( u32 triangle ) { found.insert( triangle ); } );
	EXPECT_EQ( found, std::set<u32>{ 1 } );
}
