#include "modelOperations.h"
#include "polygonPrimitives.h"
#include "testHelpers.h"

#include <core/math/boundingBox.h>
#include <core/math/geometry/polygon.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/formats/objFile.h>
#include <core/model/modelSource.h>

#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <utility>

namespace
{
std::vector<Vec3> GetPolygonPoints( const PolygonMesh& mesh, const Polygon& polygon )
{
	std::vector<Vec3> points;
	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		points.push_back( mesh.positions[mesh.vertices[polygon.firstVertex + i].position] );
	}
	return points;
}

// Note: The faces and their normals look away from the middle, every index is in range and every UV is inside the texture
void ExpectWellFormed( const PolygonMesh& mesh )
{
	for( u64 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon&          polygon = mesh.polygons[polygonIndex];
		const std::vector<Vec3> points  = GetPolygonPoints( mesh, polygon );
		const Vec3              center  = GetCentroid( points );
		EXPECT_GT( Dot( GetPolygonNormal( points ), center ), 0.0f ) << "polygon " << polygonIndex;
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const PolygonVertex& vertex = mesh.vertices[polygon.firstVertex + i];
			ASSERT_LT( vertex.position, mesh.positions.size() );
			ASSERT_LT( vertex.uv, mesh.uvs.size() );
			ASSERT_LT( vertex.normal, mesh.normals.size() );
			EXPECT_NEAR( mesh.normals[vertex.normal].LengthSq(), 1.0f, 1e-5f );
			EXPECT_GT( Dot( mesh.normals[vertex.normal], center ), 0.0f ) << "polygon " << polygonIndex;
		}
	}
	for( const Vec2& uv : mesh.uvs )
	{
		EXPECT_TRUE( uv.x >= 0.0f && uv.x <= 1.0f && uv.y >= 0.0f && uv.y <= 1.0f );
	}
}

// Note: In a closed mesh, each edge has two faces that use it in opposite directions
void ExpectClosed( const PolygonMesh& mesh )
{
	std::map<std::pair<u32, u32>, int> directed;
	for( const Polygon& polygon : mesh.polygons )
	{
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const u32 from = mesh.vertices[polygon.firstVertex + i].position;
			const u32 to   = mesh.vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position;
			++directed[{ from, to }];
		}
	}
	for( const auto& [edge, count] : directed )
	{
		EXPECT_EQ( count, 1 ) << edge.first << " to " << edge.second;
		EXPECT_EQ( directed.count( { edge.second, edge.first } ), 1u ) << edge.first << " to " << edge.second;
	}
}

u64 GetTriangleCount( const PolygonMesh& mesh )
{
	ModelDrawData data;
	mesh.BuildDrawData( data );
	return data.GetTriangleCount();
}

BoundingBox GetBounds( const PolygonMesh& mesh )
{
	BoundingBox bounds;
	for( const Vec3& position : mesh.positions )
	{
		bounds.Add( position );
	}
	return bounds;
}
} // namespace

TEST( PolygonPrimitivesTests, ACubeHasSixQuadsAroundTheOrigin )
{
	const PolygonMesh cube = PolygonPrimitives::MakeCube( 2.0f );

	EXPECT_EQ( cube.positions.size(), 8u );
	EXPECT_EQ( cube.polygons.size(), 6u );
	EXPECT_EQ( ModelOperations::GetEdges( cube ).size(), 12u );
	EXPECT_EQ( GetTriangleCount( cube ), 12u );
	EXPECT_TRUE( cube.GetMaterialSlots() == std::vector<std::string>{ "" } );
	EXPECT_TRUE( GetBounds( cube ).min == Vec3( -1.0f, -1.0f, -1.0f ) );
	EXPECT_TRUE( GetBounds( cube ).max == Vec3( 1.0f, 1.0f, 1.0f ) );
	ExpectWellFormed( cube );
	ExpectClosed( cube );
}

TEST( PolygonPrimitivesTests, ASphereHasQuadBandsAndTriangleFansAtThePoles )
{
	const PolygonMesh sphere = PolygonPrimitives::MakeUVSphere( 1.5f, 8, 4 );

	// Note: Two poles and three rings of eight positions, with eight faces in each band
	EXPECT_EQ( sphere.positions.size(), 2u + 3u * 8u );
	EXPECT_EQ( sphere.polygons.size(), 4u * 8u );
	EXPECT_EQ( ModelOperations::GetEdges( sphere ).size(), 3u * 8u + 4u * 8u );
	EXPECT_EQ( GetTriangleCount( sphere ), 2u * 8u + 2u * 2u * 8u );
	for( const Vec3& position : sphere.positions )
	{
		EXPECT_NEAR( position.Length(), 1.5f, 1e-5f );
	}
	EXPECT_NEAR( GetBounds( sphere ).max.y, 1.5f, 1e-6f );
	EXPECT_NEAR( GetBounds( sphere ).min.y, -1.5f, 1e-6f );
	ExpectWellFormed( sphere );
	ExpectClosed( sphere );
}

TEST( PolygonPrimitivesTests, ACylinderHasQuadSidesAndTwoCaps )
{
	const PolygonMesh cylinder = PolygonPrimitives::MakeCylinder( 0.5f, 3.0f, 6 );

	EXPECT_EQ( cylinder.positions.size(), 12u );
	EXPECT_EQ( cylinder.polygons.size(), 8u );
	EXPECT_EQ( ModelOperations::GetEdges( cylinder ).size(), 18u );
	EXPECT_EQ( cylinder.polygons[6].vertexCount, 6u );
	EXPECT_EQ( cylinder.polygons[7].vertexCount, 6u );
	EXPECT_NEAR( GetBounds( cylinder ).max.y, 1.5f, 1e-6f );
	EXPECT_NEAR( GetBounds( cylinder ).min.y, -1.5f, 1e-6f );
	EXPECT_NEAR( GetBounds( cylinder ).max.z, 0.5f, 1e-6f );
	ExpectWellFormed( cylinder );
	ExpectClosed( cylinder );
}

TEST( PolygonPrimitivesTests, ShapesKeepTheirFacesThroughFbxAndObj )
{
	ModelSource source;
	source.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ) );
	source.AddMesh( "Sphere", PolygonPrimitives::MakeUVSphere( 1.0f, 12, 6 ) );
	source.AddMesh( "Cylinder", PolygonPrimitives::MakeCylinder( 1.0f, 2.0f, 12 ) );

	ScopedTempDir directory;
	for( const char* name : { "testShapes.fbx", "testShapes.obj" } )
	{
		SCOPED_TRACE( name );
		const std::string path = directory.GetPath() + "/" + name;
		const bool        bFbx = std::string( name ).ends_with( ".fbx" );
		ModelSource       loaded;
		ASSERT_TRUE( bFbx ? FbxFile::Export( path, source ) : ObjFile::Export( path, source ) );
		ASSERT_TRUE( bFbx ? FbxFile::Import( path, loaded ) : ObjFile::Import( path, loaded ) );
		ASSERT_EQ( loaded.meshes.size(), 3u );
		for( u64 i = 0; i < 3; ++i )
		{
			const PolygonMesh& before = source.meshes[i].geometry;
			const PolygonMesh& after  = loaded.meshes[i].geometry;
			EXPECT_EQ( after.polygons.size(), before.polygons.size() );
			EXPECT_EQ( ModelOperations::GetEdges( after ).size(), ModelOperations::GetEdges( before ).size() );
			EXPECT_EQ( GetTriangleCount( after ), GetTriangleCount( before ) );
		}
	}
}

TEST( PolygonPrimitivesTests, ABoxHasItsOwnWidthHeightAndDepth )
{
	const PolygonMesh box = PolygonPrimitives::MakeBox( Vec3( 4.0f, 2.0f, 1.0f ) );

	EXPECT_EQ( box.polygons.size(), 6u );
	EXPECT_TRUE( GetBounds( box ).min == Vec3( -2.0f, -1.0f, -0.5f ) );
	EXPECT_TRUE( GetBounds( box ).max == Vec3( 2.0f, 1.0f, 0.5f ) );
	ExpectWellFormed( box );
	ExpectClosed( box );
}

TEST( PolygonPrimitivesTests, ACylindersHeightSegmentsAreRingsAlongItsSides )
{
	const PolygonMesh cylinder = PolygonPrimitives::MakeCylinder( 0.5f, 3.0f, 6, 3 );

	// Note: Four rings of six positions, with three bands of six quads and the two caps
	EXPECT_EQ( cylinder.positions.size(), 4u * 6u );
	EXPECT_EQ( cylinder.polygons.size(), 3u * 6u + 2u );
	EXPECT_EQ( ModelOperations::GetEdges( cylinder ).size(), 4u * 6u + 3u * 6u );
	EXPECT_NEAR( cylinder.positions[6].y, 0.5f, 1e-6f );
	EXPECT_NEAR( cylinder.positions[12].y, -0.5f, 1e-6f );
	ExpectWellFormed( cylinder );
	ExpectClosed( cylinder );
}

TEST( PolygonPrimitivesTests, ATaperedBoxHasFlatSidesThatLeanToItsTop )
{
	const PolygonMesh box = PolygonPrimitives::MakeBox( Vec3( 4.0f, 2.0f, 2.0f ), Vec2( 0.5f, 1.5f ) );

	for( const Vec3& position : box.positions )
	{
		EXPECT_FLOAT_EQ( fabsf( position.x ), position.y > 0.0f ? 1.0f : 2.0f );
		EXPECT_FLOAT_EQ( fabsf( position.z ), position.y > 0.0f ? 1.5f : 1.0f );
	}
	for( const Polygon& polygon : box.polygons )
	{
		// Note: The left and right sides look up, and the front and back ones down
		const Vec3 normal = box.normals[box.vertices[polygon.firstVertex].normal];
		EXPECT_TRUE( IsClose( normal, GetPolygonNormal( GetPolygonPoints( box, polygon ) ), 1e-6f ) );
		if( fabsf( normal.y ) < 0.9f )
		{
			EXPECT_EQ( normal.y > 0.0f, fabsf( normal.x ) > 0.1f );
		}
	}
	ExpectWellFormed( box );
	ExpectClosed( box );
}

TEST( PolygonPrimitivesTests, ATaperedCylinderChangesItsRadiusEvenly )
{
	const PolygonMesh cylinder = PolygonPrimitives::MakeCylinder( 1.0f, 2.0f, 8, 2, 0.5f );

	const float kRadii[] = { 0.5f, 0.75f, 1.0f };
	for( u32 i = 0; i < 24; ++i )
	{
		EXPECT_NEAR( hypotf( cylinder.positions[i].x, cylinder.positions[i].z ), kRadii[i / 8], 1e-6f );
	}

	// Note: Each normal is square to the side, from the bottom to the top of its corner
	for( u32 segment = 0; segment < 8; ++segment )
	{
		EXPECT_NEAR( Dot( cylinder.normals[segment], cylinder.positions[segment] - cylinder.positions[16 + segment] ), 0.0f, 1e-6f );
	}
	ExpectWellFormed( cylinder );
	ExpectClosed( cylinder );
}

TEST( PolygonPrimitivesTests, ACapsuleIsTwoSpheresAndTheConeThatTouchesBoth )
{
	for( const float topScale : { 1.0f, 0.4f, 1.8f } )
	{
		SCOPED_TRACE( topScale );
		const float       radius    = 0.5f;
		const float       topRadius = radius * topScale;
		const PolygonMesh capsule   = PolygonPrimitives::MakeCapsule( radius, 3.0f, 8, 3, topScale );

		// Note: Two poles, four rings for each end, and the bands between them
		EXPECT_EQ( capsule.positions.size(), 2u + 6u * 8u );
		EXPECT_EQ( capsule.polygons.size(), 7u * 8u );
		EXPECT_NEAR( GetBounds( capsule ).max.y, 1.5f, 1e-6f );
		EXPECT_NEAR( GetBounds( capsule ).min.y, -1.5f, 1e-6f );

		// Note: Each point is on its sphere, along its normal
		const Vec3 top( 0.0f, 1.5f - topRadius, 0.0f );
		const Vec3 bottom( 0.0f, radius - 1.5f, 0.0f );
		for( u64 i = 0; i < capsule.positions.size(); ++i )
		{
			const bool bTop = i < 25;
			EXPECT_TRUE( IsClose( capsule.positions[i], ( bTop ? top : bottom ) + capsule.normals[i] * Scalar( bTop ? topRadius : radius ), 1e-5f ) ) << i;
		}

		// Note: The side is square to the normal, which is the same at both ends
		for( u32 segment = 0; segment < 8; ++segment )
		{
			EXPECT_TRUE( IsClose( capsule.normals[17 + segment], capsule.normals[25 + segment], 1e-6f ) );
			EXPECT_NEAR( Dot( capsule.normals[17 + segment], capsule.positions[17 + segment] - capsule.positions[25 + segment] ), 0.0f, 1e-5f );
		}
		ExpectWellFormed( capsule );
		ExpectClosed( capsule );
	}
}

TEST( PolygonPrimitivesTests, ParametersMakeEachShapeOrNothing )
{
	for( const PrimitiveShape shape : { PrimitiveShape::Cube, PrimitiveShape::UVSphere, PrimitiveShape::Cylinder, PrimitiveShape::Capsule } )
	{
		SCOPED_TRACE( PolygonPrimitives::GetName( shape ) );
		const PrimitiveParameters parameters = PrimitiveParameters::Make( shape );
		const PolygonMesh         mesh       = PolygonPrimitives::Make( parameters );
		ASSERT_FALSE( mesh.polygons.empty() );
		ExpectWellFormed( mesh );
		ExpectClosed( mesh );
	}

	PrimitiveParameters flat = PrimitiveParameters::Make( PrimitiveShape::Cylinder );
	flat.depth               = 0.0f;
	EXPECT_TRUE( PolygonPrimitives::Make( flat ).polygons.empty() );

	PrimitiveParameters pointed = PrimitiveParameters::Make( PrimitiveShape::Cube );
	pointed.topScale.y          = 0.0f;
	EXPECT_TRUE( PolygonPrimitives::Make( pointed ).polygons.empty() );

	// Note: Both round ends have to fit in the length
	PrimitiveParameters capsule = PrimitiveParameters::Make( PrimitiveShape::Capsule );
	capsule.radius              = capsule.depth * 0.5f;
	EXPECT_TRUE( PolygonPrimitives::Make( capsule ).polygons.empty() );
	capsule.radius     = capsule.depth * 0.25f;
	capsule.topScale.x = 2.0f;
	EXPECT_TRUE( PolygonPrimitives::Make( capsule ).polygons.empty() );
	EXPECT_TRUE( PolygonPrimitives::Make( PrimitiveParameters() ).polygons.empty() );
	EXPECT_STREQ( PolygonPrimitives::GetName( PrimitiveShape::None ), "" );
}
