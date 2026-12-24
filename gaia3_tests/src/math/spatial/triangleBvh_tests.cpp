#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/geometry/intersection.h>
#include <core/math/geometry/raycast.h>
#include <core/math/matrixTransforms.h>
#include <core/math/spatial/triangleBvh.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/objFile.h>

#include <algorithm>
#include <cfloat>
#include <random>

namespace
{
ModelDrawData MakeSphereMesh()
{
	// Note: A sphere of radius 1
	ModelDefinition definition;
	ModelDrawData   mesh;
	EXPECT_TRUE( ObjFile::Import( GAIA3_ASSETS_PATH "models/sphere.obj", definition, mesh ) );
	for( Vec3& position : mesh.positions )
	{
		position = position * Scalar( 2.0f );
	}
	return mesh;
}

// Note: The rays start on a sphere of radius 3 and go to a point near the center. A few of them miss
std::vector<Ray> MakeRays( u32 count )
{
	std::mt19937                          random( 5 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	std::vector<Ray>                      rays;
	for( u32 i = 0; i < count; ++i )
	{
		const Vec3 from = Normalize( Vec3( unit( random ), unit( random ), unit( random ) ) + Vec3( Scalar( 0.01f ) ) ) * Scalar( 3.0f );
		const Vec3 to   = Vec3( unit( random ), unit( random ), unit( random ) ) * Scalar( 1.2f );
		rays.push_back( Ray( from, to - from ) );
	}
	return rays;
}

} // namespace

TEST( TriangleBvhTests, AnEmptyMeshIsNeverHit )
{
	const TriangleBvh mesh;
	RayHit            hit;
	u32               triangle = 0;
	EXPECT_TRUE( mesh.IsEmpty() );
	EXPECT_FALSE( mesh.RaycastLocal( Ray( Vec3::V_Zero, Vec3::V_Front ), FLT_MAX, hit, triangle ) );
}

TEST( TriangleBvhTests, FindsTheTrianglesInABoxBeforeAnyRaycast )
{
	const ModelDrawData data = MakeSphereMesh();
	TriangleBvh         mesh;
	mesh.SetMesh( data.positions, data.indices );

	const BoundingBox query{ Vec3( 0.2f, 0.1f, -1.5f ), Vec3( 1.5f, 0.6f, 0.3f ) };
	std::vector<u32>  found = mesh.Query( AxisAlignedBox( query ) );
	std::sort( found.begin(), found.end() );

	std::vector<u32> expected;
	for( u32 i = 0; i < mesh.GetTriangleCount(); ++i )
	{
		const Triangle triangle = mesh.GetTriangle( i );
		BoundingBox    bounds;
		bounds.Add( triangle.a );
		bounds.Add( triangle.b );
		bounds.Add( triangle.c );
		if( Intersects( AxisAlignedBox( bounds ), AxisAlignedBox( query ) ) )
		{
			expected.push_back( i );
		}
	}
	EXPECT_FALSE( expected.empty() );
	EXPECT_EQ( found, expected );
}

TEST( TriangleBvhTests, FindsTheSameTriangleAsTestingEveryOne )
{
	const ModelDrawData data = MakeSphereMesh();
	TriangleBvh         mesh;
	mesh.SetMesh( data.positions, data.indices );
	EXPECT_EQ( mesh.GetTriangleCount(), data.indices.size() / 3 );

	for( const Ray& ray : MakeRays( 200 ) )
	{
		RayHit     expected;
		u32        expectedTriangle = 0;
		const bool bExpected        = Raycast( ray, data.positions, data.indices, expected, expectedTriangle );

		RayHit     hit;
		u32        triangle = 0;
		const bool bHit     = mesh.RaycastLocal( ray, FLT_MAX, hit, triangle );
		ASSERT_EQ( bHit, bExpected );
		if( bHit )
		{
			EXPECT_NEAR( hit.distance, expected.distance, 1e-4f );
		}
	}
}

TEST( TriangleBvhTests, MaxDistanceStopsShortOfTheMesh )
{
	const ModelDrawData data = MakeSphereMesh();
	TriangleBvh         mesh;
	mesh.SetMesh( data.positions, data.indices );

	RayHit hit;
	u32    triangle = 0;
	EXPECT_TRUE( mesh.RaycastLocal( Ray( Vec3::V_Back * Scalar( 3.0f ), Vec3::V_Front ), 2.5f, hit, triangle ) );
	EXPECT_NEAR( hit.distance, 2.0f, 0.01f );
	EXPECT_FALSE( mesh.RaycastLocal( Ray( Vec3::V_Back * Scalar( 3.0f ), Vec3::V_Front ), 1.5f, hit, triangle ) );
}

TEST( TriangleBvhTests, RaycastWorldPlacesTheMeshByItsMatrix )
{
	const ModelDrawData data = MakeSphereMesh();
	TriangleBvh         mesh;
	mesh.SetMesh( data.positions, data.indices );

	const Matrix44    matrix = MakeTranslation( Vec3( 2.0f, -1.0f, 4.0f ) ) * GetMatrix44FromEuler( Vec3( 20.0f, 35.0f, -10.0f ), EulerOrder::XYZ ) * MakeScale( Vec3( 2.0f, 0.5f, 1.5f ) );
	std::vector<Vec3> worldPositions;
	for( const Vec3& position : data.positions )
	{
		worldPositions.push_back( TransformPoint( matrix, position ) );
	}

	for( const Ray& localRay : MakeRays( 100 ) )
	{
		const Ray  ray = localRay.Transformed( matrix );
		RayHit     expected;
		u32        expectedTriangle = 0;
		const bool bExpected        = Raycast( ray, worldPositions, data.indices, expected, expectedTriangle );

		RayHit     hit;
		u32        triangle = 0;
		const bool bHit     = mesh.RaycastWorld( ray, matrix, FLT_MAX, hit, triangle );
		ASSERT_EQ( bHit, bExpected );
		if( bHit )
		{
			EXPECT_NEAR( hit.distance, expected.distance, 1e-3f );
			EXPECT_NEAR( hit.point.Distance( expected.point ), 0.0f, 1e-3f );
			EXPECT_GT( hit.normal.Dot( expected.normal ), 0.999f );
		}
	}
}
