#include <core/physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <vector>

namespace
{
// Note: Two triangles that share the edge from a to b, each with its own copy of the corners. The first one faces up, and the far corner of
// the second one is at height
CollisionMesh MakePair( float height, const Vec3& scale = Vec3::V_One )
{
	const Vec3 a( 0.0f, 0.0f, 1.0f );
	const Vec3 b( 0.0f, 0.0f, -1.0f );
	return CollisionMesh( { a, b, Vec3( -2.0f, 0.0f, 0.0f ), b, a, Vec3( 2.0f, height, 0.0f ) }, { 0, 1, 2, 3, 4, 5 }, scale );
}
} // namespace

TEST( CollisionMeshTests, FindsHowTrianglesMeetThoughTheirVerticesRepeat )
{
	EXPECT_EQ( MakePair( 0.0f ).GetSurfaceTriangle( 0 ).edges[0], SurfaceEdge::Flat );
	EXPECT_EQ( MakePair( 1.0f ).GetSurfaceTriangle( 0 ).edges[0], SurfaceEdge::Concave );
	EXPECT_EQ( MakePair( 1.0f ).GetSurfaceTriangle( 1 ).edges[0], SurfaceEdge::Concave );
	EXPECT_EQ( MakePair( -1.0f ).GetSurfaceTriangle( 0 ).edges[0], SurfaceEdge::Convex );

	// Note: There is no triangle on the other side
	EXPECT_EQ( MakePair( 0.0f ).GetSurfaceTriangle( 0 ).edges[1], SurfaceEdge::Convex );
	EXPECT_EQ( MakePair( 0.0f ).GetSurfaceTriangle( 1 ).edges[2], SurfaceEdge::Convex );
}

TEST( CollisionMeshTests, FindsTheEdgeFarthestAlongADirection )
{
	const CollisionMesh mesh = MakePair( 0.0f );
	EXPECT_EQ( mesh.GetSurfaceTriangle( 0 ).GetFarthestEdge( Vec3::V_Right ), SurfaceEdge::Flat );
	EXPECT_EQ( mesh.GetSurfaceTriangle( 0 ).GetFarthestEdge( Vec3( -1.0f, 0.0f, 0.5f ) ), SurfaceEdge::Convex );

	// Note: The corner between a flat edge and one that sticks out
	EXPECT_EQ( mesh.GetSurfaceTriangle( 0 ).GetFarthestEdge( Vec3::V_Back ), SurfaceEdge::Convex );
}

TEST( CollisionMeshTests, KeepsItsFrontWhateverTheScale )
{
	const CollisionMesh scaled = MakePair( 0.0f, Vec3( 2.0f, 1.0f, 3.0f ) );
	EXPECT_EQ( scaled.GetBounds().min, Vec3( -4.0f, 0.0f, -3.0f ) );
	EXPECT_EQ( scaled.GetBounds().max, Vec3( 4.0f, 0.0f, 3.0f ) );

	const CollisionMesh mirrored = MakePair( 0.0f, Vec3( -1.0f, 1.0f, 1.0f ) );
	EXPECT_EQ( mirrored.GetTriangle( 0 ).GetNormal(), MakePair( 0.0f ).GetTriangle( 0 ).GetNormal() );
	EXPECT_EQ( mirrored.GetSurfaceTriangle( 0 ).GetFarthestEdge( -Vec3::V_Right ), SurfaceEdge::Flat );
}

TEST( CollisionMeshTests, LeavesOutTrianglesWithoutArea )
{
	const CollisionMesh mesh( { Vec3::V_Zero, Vec3::V_Right, Vec3::V_Up }, { 0, 1, 2, 0, 1, 1 } );
	EXPECT_EQ( mesh.GetTriangleCount(), 1u );

	const CollisionMesh empty( {}, {} );
	EXPECT_EQ( empty.GetTriangleCount(), 0u );
	EXPECT_TRUE( empty.GetBounds().IsEmpty() );
	EXPECT_TRUE( empty.Query( BoundingBox{ -Vec3::V_One, Vec3::V_One } ).empty() );
}

TEST( CollisionMeshTests, FindsTheTrianglesInABox )
{
	const std::vector<u32> found = MakePair( 0.0f ).Query( BoundingBox{ Vec3( 0.5f, -0.1f, -0.1f ), Vec3( 1.0f, 0.1f, 0.1f ) } );
	EXPECT_EQ( found, std::vector<u32>{ 1 } );
}
