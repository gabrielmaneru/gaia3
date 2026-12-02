#include "modelOperations.h"
#include "testAsserts.h"
#include "testSkinning.h"

#include <gfx/model/modelData.h>
#include <gfx/model/polygonMesh.h>
#include <gfx/model/skeleton.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>
#include <math/transform.h>
#include <math/vectorTransforms.h>

#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>
#include <set>
#include <string>
#include <vector>

namespace
{
void AddPolygon( PolygonMesh& mesh, std::initializer_list<u32> positions, const std::string& slot = "", u32 normal = PolygonVertex::kNoIndex )
{
	Polygon polygon;
	polygon.firstVertex  = static_cast<u32>( mesh.vertices.size() );
	polygon.vertexCount  = static_cast<u32>( positions.size() );
	polygon.materialSlot = slot;
	for( const u32 position : positions )
	{
		mesh.vertices.push_back( PolygonVertex{ position, PolygonVertex::kNoIndex, normal } );
	}
	mesh.polygons.push_back( polygon );
}

PolygonMesh MakeCube()
{
	PolygonMesh mesh;
	mesh.positions = { Vec3( -1.0f, -1.0f, -1.0f ), Vec3( 1.0f, -1.0f, -1.0f ), Vec3( 1.0f, 1.0f, -1.0f ), Vec3( -1.0f, 1.0f, -1.0f ), Vec3( -1.0f, -1.0f, 1.0f ), Vec3( 1.0f, -1.0f, 1.0f ), Vec3( 1.0f, 1.0f, 1.0f ), Vec3( -1.0f, 1.0f, 1.0f ) };
	mesh.normals   = { Vec3( 0.0f, 0.0f, -1.0f ), Vec3( 0.0f, 0.0f, 1.0f ), Vec3( -1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, -1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	AddPolygon( mesh, { 0, 3, 2, 1 }, "", 0 );
	AddPolygon( mesh, { 4, 5, 6, 7 }, "", 1 );
	AddPolygon( mesh, { 0, 4, 7, 3 }, "", 2 );
	AddPolygon( mesh, { 1, 2, 6, 5 }, "", 3 );
	AddPolygon( mesh, { 0, 1, 5, 4 }, "", 4 );
	AddPolygon( mesh, { 3, 7, 6, 2 }, "", 5 );
	return mesh;
}

PolygonMesh MakeHexagonalPrism()
{
	PolygonMesh mesh;
	for( int ring = 0; ring < 2; ++ring )
	{
		for( int i = 0; i < 6; ++i )
		{
			const float angle = ToRadians( 60.0f * static_cast<float>( i ) );
			mesh.positions.push_back( Vec3( cosf( angle ), static_cast<float>( ring ), -sinf( angle ) ) );
		}
	}
	AddPolygon( mesh, { 6, 7, 8, 9, 10, 11 } );
	AddPolygon( mesh, { 0, 5, 4, 3, 2, 1 } );
	for( u32 i = 0; i < 6; ++i )
	{
		const u32 next = ( i + 1 ) % 6;
		AddPolygon( mesh, { i, next, next + 6, i + 6 } );
	}
	return mesh;
}

PolygonMesh MakeTriangleGeometry( float x, const std::string& slot )
{
	PolygonMesh geometry;
	geometry.positions = { Vec3( x, 0.0f, 0.0f ), Vec3( x + 1.0f, 0.0f, 0.0f ), Vec3( x, 1.0f, 0.0f ) };
	AddPolygon( geometry, { 0, 1, 2 }, slot );
	return geometry;
}

// Note: Each mesh on a bone of its own, mesh and bone sharing their index
ModelAsset MakeThreeMeshes()
{
	PolygonMesh first = MakeTriangleGeometry( 0.0f, "stone" );
	first.positions.insert( first.positions.end(), { Vec3( 10.0f, 0.0f, 0.0f ), Vec3( 11.0f, 0.0f, 0.0f ), Vec3( 10.0f, 1.0f, 0.0f ) } );
	AddPolygon( first, { 3, 4, 5 }, "wood" );

	ModelAsset asset;
	asset.AddMesh( "first", first );
	asset.AddMesh( "second", MakeTriangleGeometry( 20.0f, "stone" ) );
	asset.AddMesh( "third", MakeTriangleGeometry( 30.0f, "metal" ) );
	return asset;
}

std::vector<std::string> GetBoneNames( const ModelAsset& asset )
{
	std::vector<std::string> names;
	for( const BoneData& bone : asset.skeleton.bones )
	{
		names.push_back( bone.name );
	}
	return names;
}

std::vector<std::string> GetMeshNames( const ModelAsset& asset )
{
	std::vector<std::string> names;
	for( const ModelAsset::Mesh& mesh : asset.meshes )
	{
		names.push_back( mesh.name );
	}
	return names;
}

Vec3 GetModelPosition( const ModelAsset& asset, u32 meshIndex, u32 position )
{
	return Vec3( asset.GetMeshMatrix( meshIndex ) * Vec4( asset.meshes[meshIndex].geometry.positions[position], 1.0f ) );
}
const Vec3& GetVertexNormal( const PolygonMesh& mesh, u64 polygonIndex, u32 vertex )
{
	return mesh.normals[mesh.vertices[mesh.polygons[polygonIndex].firstVertex + vertex].normal];
}

const Vec3& GetVertexPosition( const PolygonMesh& mesh, u64 polygonIndex, u32 vertex )
{
	return mesh.positions[mesh.vertices[mesh.polygons[polygonIndex].firstVertex + vertex].position];
}

Vec3 GetWindingNormal( const PolygonMesh& mesh, u64 polygonIndex )
{
	const Vec3& a = GetVertexPosition( mesh, polygonIndex, 0 );
	const Vec3& b = GetVertexPosition( mesh, polygonIndex, 1 );
	const Vec3& c = GetVertexPosition( mesh, polygonIndex, 2 );
	return Cross( b - a, c - a ).Normalized();
}

std::vector<std::string> GetBuiltMeshNames( const ModelAsset& asset )
{
	ModelData data;
	asset.BuildModelData( data );

	std::vector<std::string> names;
	for( const MeshData& meshData : data.meshes )
	{
		names.push_back( meshData.name );
	}
	return names;
}
} // namespace

TEST( ModelOperationsTests, TransformMovesTurnsAndScalesThePositions )
{
	PolygonMesh mesh = MakeCube();

	ModelOperations::Transform( mesh, Transform( Vec3( 5.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ).ToMatrix44() );

	EXPECT_TRUE( IsClose( mesh.positions[0], Vec3( 3.0f, -2.0f, -2.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.positions[6], Vec3( 7.0f, 2.0f, 2.0f ), 1e-5f ) );

	EXPECT_TRUE( IsClose( mesh.normals[5], Vec3::V_Up, 1e-5f ) );
}

TEST( ModelOperationsTests, CentimetresToMetresAndBackKeepsTheModel )
{
	PolygonMesh mesh = MakeCube();
	ModelOperations::Transform( mesh, Transform( Vec3::V_Zero, Quat(), Vec3( 100.0f, 100.0f, 100.0f ) ).ToMatrix44() );
	EXPECT_TRUE( IsClose( mesh.positions[6], Vec3( 100.0f, 100.0f, 100.0f ), 1e-3f ) );

	ModelOperations::Transform( mesh, Transform( Vec3::V_Zero, Quat(), Vec3( 0.01f, 0.01f, 0.01f ) ).ToMatrix44() );
	EXPECT_TRUE( IsClose( mesh.positions[0], Vec3( -1.0f, -1.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.positions[6], Vec3( 1.0f, 1.0f, 1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.normals[5], Vec3::V_Up, 1e-5f ) );
}

TEST( ModelOperationsTests, UnevenScaleKeepsNormalsAtRightAnglesToTheSurface )
{
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, -1.0f ), Vec3( -1.0f, 1.0f, 0.0f ) };
	mesh.normals   = { Vec3( 1.0f, 1.0f, 0.0f ).Normalized() };
	AddPolygon( mesh, { 0, 1, 2 }, "", 0 );

	ModelOperations::Transform( mesh, Transform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 1.0f, 1.0f ) ).ToMatrix44() );

	EXPECT_TRUE( IsClose( mesh.normals[0], GetWindingNormal( mesh, 0 ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.normals[0], Vec3( 0.5f, 1.0f, 0.0f ).Normalized(), 1e-5f ) );
}

TEST( ModelOperationsTests, MirroringKeepsFacesFacingOut )
{
	PolygonMesh mesh = MakeCube();

	ModelOperations::Transform( mesh, Transform( Vec3::V_Zero, Quat(), Vec3( -1.0f, 1.0f, 1.0f ) ).ToMatrix44() );

	for( u64 polygon = 0; polygon < mesh.polygons.size(); ++polygon )
	{
		const Vec3  windingNormal = GetWindingNormal( mesh, polygon );
		const Vec3& storedNormal  = GetVertexNormal( mesh, polygon, 0 );
		EXPECT_GT( Dot( windingNormal, storedNormal ), 0.99f ) << "polygon " << polygon;
		EXPECT_GT( Dot( storedNormal, GetVertexPosition( mesh, polygon, 0 ) ), 0.0f ) << "polygon " << polygon;
	}
}

TEST( ModelOperationsTests, FlipFacesTurnsEveryFaceAround )
{
	PolygonMesh mesh   = MakeCube();
	const Vec3  before = GetWindingNormal( mesh, 5 );

	ModelOperations::FlipFaces( mesh );

	EXPECT_TRUE( IsClose( GetWindingNormal( mesh, 5 ), -before, 1e-5f ) );
	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 5, 0 ), -Vec3::V_Up, 1e-5f ) );
	EXPECT_EQ( mesh.polygons[5].vertexCount, 4u );
}

TEST( ModelOperationsTests, AutoSmoothKeepsACubesEdgesHard )
{
	PolygonMesh mesh = MakeCube();
	mesh.normals.clear();
	for( PolygonVertex& vertex : mesh.vertices )
	{
		vertex.normal = PolygonVertex::kNoIndex;
	}

	ModelOperations::AutoSmooth( mesh, 30.0f );

	// Note: Faces meet at 90 degrees, so every vertex takes its face's normal
	EXPECT_EQ( mesh.normals.size(), 6u );
	for( u64 polygon = 0; polygon < mesh.polygons.size(); ++polygon )
	{
		for( u32 vertex = 0; vertex < 4; ++vertex )
		{
			EXPECT_TRUE( IsClose( GetVertexNormal( mesh, polygon, vertex ), GetWindingNormal( mesh, polygon ), 1e-5f ) );
		}
	}
}

TEST( ModelOperationsTests, AutoSmoothAtFullAngleRoundsACube )
{
	PolygonMesh mesh = MakeCube();

	ModelOperations::AutoSmooth( mesh, 180.0f );

	EXPECT_EQ( mesh.normals.size(), 8u );
	for( u64 polygon = 0; polygon < mesh.polygons.size(); ++polygon )
	{
		for( u32 vertex = 0; vertex < 4; ++vertex )
		{
			EXPECT_TRUE( IsClose( GetVertexNormal( mesh, polygon, vertex ), GetVertexPosition( mesh, polygon, vertex ).Normalized(), 1e-5f ) );
		}
	}
}

TEST( ModelOperationsTests, AutoSmoothRoundsACylinderAndKeepsItsCapsFlat )
{
	PolygonMesh mesh = MakeHexagonalPrism();

	// Note: The sides meet at 60 degrees and the caps at 90
	ModelOperations::AutoSmooth( mesh, 70.0f );

	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 0, 0 ), Vec3::V_Up, 1e-5f ) );
	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 1, 0 ), -Vec3::V_Up, 1e-5f ) );

	const Vec3& sideNormal = GetVertexNormal( mesh, 2, 0 );
	EXPECT_TRUE( IsClose( sideNormal, Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_EQ( mesh.vertices[mesh.polygons[2].firstVertex].normal, mesh.vertices[mesh.polygons[7].firstVertex + 1].normal );
}

TEST( ModelOperationsTests, AutoSmoothOnlyChangesTheGivenPolygons )
{
	PolygonMesh mesh = MakeCube();

	ModelOperations::AutoSmooth( mesh, 180.0f, { 5 } );

	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 5, 0 ), GetVertexPosition( mesh, 5, 0 ).Normalized(), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 2, 0 ), Vec3( -1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( ModelOperationsTests, SmoothingSomeFacesMatchesSmoothingAll )
{
	// Note: Smoothing a few faces looks at their neighbours too, so they come out the same
	PolygonMesh all = MakeHexagonalPrism();
	ModelOperations::AutoSmooth( all, 70.0f );

	PolygonMesh some = MakeHexagonalPrism();
	ModelOperations::AutoSmooth( some, 70.0f, { 0, 3 } );

	for( const u64 polygon : { 0u, 3u } )
	{
		for( u32 vertex = 0; vertex < some.polygons[polygon].vertexCount; ++vertex )
		{
			EXPECT_TRUE( IsClose( GetVertexNormal( some, polygon, vertex ), GetVertexNormal( all, polygon, vertex ), 1e-5f ) ) << "polygon " << polygon << " vertex " << vertex;
		}
	}

	EXPECT_EQ( some.vertices[some.polygons[4].firstVertex].normal, PolygonVertex::kNoIndex );
}

TEST( ModelOperationsTests, MergingFlatFacesTurnsATriangulatedCubeIntoQuads )
{
	const PolygonMesh quads = MakeCube();
	PolygonMesh       mesh;
	mesh.positions = quads.positions;
	mesh.normals   = quads.normals;
	mesh.uvs       = { Vec2( 0.0f, 0.0f ), Vec2( 1.0f, 0.0f ), Vec2( 1.0f, 1.0f ), Vec2( 0.0f, 1.0f ) };
	for( const Polygon& quad : quads.polygons )
	{
		auto vertex = [&]( u32 i ) { return PolygonVertex{ quads.vertices[quad.firstVertex + i].position, i, quads.vertices[quad.firstVertex + i].normal }; };
		for( const u32 third : { 2u, 3u } )
		{
			mesh.polygons.push_back( Polygon{ static_cast<u32>( mesh.vertices.size() ), 3, "" } );
			mesh.vertices.insert( mesh.vertices.end(), { vertex( 0 ), vertex( third - 1 ), vertex( third ) } );
		}
	}
	ASSERT_EQ( mesh.polygons.size(), 12u );

	std::vector<u32> joined;
	EXPECT_EQ( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f, {}, &joined ), 6u );

	ASSERT_EQ( mesh.polygons.size(), 6u );
	EXPECT_EQ( joined.size(), 6u );
	for( u64 polygon = 0; polygon < mesh.polygons.size(); ++polygon )
	{
		EXPECT_EQ( mesh.polygons[polygon].vertexCount, 4u ) << "polygon " << polygon;
	}
	EXPECT_EQ( mesh.positions.size(), 8u );
	EXPECT_EQ( mesh.GetEdges().size(), 12u );

	ModelData data;
	mesh.BuildModelData( data );
	EXPECT_EQ( data.GetTriangleCount(), 12u );
}

TEST( ModelOperationsTests, MergingFlatFacesJoinsAFanIntoACap )
{
	PolygonMesh mesh = MakeHexagonalPrism();
	PolygonMesh fanned;
	fanned.positions = mesh.positions;
	for( u32 i = 1; i + 1 < 6; ++i )
	{
		AddPolygon( fanned, { 6, 6 + i, 7 + i } );
		AddPolygon( fanned, { 0, 6 - i, 5 - i } );
	}
	for( u64 side = 2; side < mesh.polygons.size(); ++side )
	{
		const Polygon& polygon = mesh.polygons[side];
		AddPolygon( fanned, { mesh.vertices[polygon.firstVertex].position, mesh.vertices[polygon.firstVertex + 1].position, mesh.vertices[polygon.firstVertex + 2].position, mesh.vertices[polygon.firstVertex + 3].position } );
	}

	EXPECT_EQ( ModelOperations::MergeFlatFaces( fanned, 1.0f, 30.0f ), 6u );

	ASSERT_EQ( fanned.polygons.size(), 8u );
	EXPECT_EQ( fanned.polygons[0].vertexCount, 6u );
	EXPECT_EQ( fanned.polygons[1].vertexCount, 6u );
	EXPECT_EQ( fanned.polygons[2].vertexCount, 4u );
	EXPECT_TRUE( IsClose( GetWindingNormal( fanned, 0 ), Vec3::V_Up, 1e-4f ) );
}

TEST( ModelOperationsTests, MergingFlatFacesKeepsBendsSeamsAndMaterials )
{
	auto makeSquare = []( float foldHeight, u32 secondUV, const std::string& secondSlot ) {
		PolygonMesh mesh;
		mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, foldHeight ), Vec3( 0.0f, 1.0f, 0.0f ) };
		mesh.uvs       = { Vec2( 0.0f, 0.0f ), Vec2( 1.0f, 1.0f ) };
		mesh.vertices  = { PolygonVertex{ 0, 0 }, PolygonVertex{ 1, 0 }, PolygonVertex{ 3, 0 }, PolygonVertex{ 1, 0 }, PolygonVertex{ 2, 0 }, PolygonVertex{ 3, secondUV } };
		mesh.polygons  = { Polygon{ 0, 3, "stone" }, Polygon{ 3, 3, secondSlot } };
		return mesh;
	};

	PolygonMesh flat = makeSquare( 0.0f, 0, "stone" );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( flat, 1.0f, 30.0f ), 1u );
	EXPECT_EQ( flat.polygons.size(), 1u );

	PolygonMesh folded = makeSquare( 1.0f, 0, "stone" );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( folded, 1.0f, 30.0f ), 0u );

	PolygonMesh seam = makeSquare( 0.0f, 1, "stone" );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( seam, 1.0f, 30.0f ), 0u );

	PolygonMesh materials = makeSquare( 0.0f, 0, "wood" );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( materials, 1.0f, 30.0f ), 0u );
	EXPECT_EQ( materials.polygons.size(), 2u );
}

namespace
{
bool IsConvexAroundUp( const PolygonMesh& mesh, const Polygon& polygon )
{
	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		const Vec3& previous = mesh.positions[mesh.vertices[polygon.firstVertex + ( i + polygon.vertexCount - 1 ) % polygon.vertexCount].position];
		const Vec3& current  = mesh.positions[mesh.vertices[polygon.firstVertex + i].position];
		const Vec3& next     = mesh.positions[mesh.vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position];
		if( Dot( Cross( current - previous, next - current ), Vec3::V_Up ) < -1e-6f )
			return false;
	}
	return true;
}

float GetFanArea( const PolygonMesh& mesh )
{
	float area = 0.0f;
	for( const Polygon& polygon : mesh.polygons )
	{
		const Vec3& origin = mesh.positions[mesh.vertices[polygon.firstVertex].position];
		for( u32 i = 1; i + 1 < polygon.vertexCount; ++i )
		{
			const Vec3& b = mesh.positions[mesh.vertices[polygon.firstVertex + i].position];
			const Vec3& c = mesh.positions[mesh.vertices[polygon.firstVertex + i + 1].position];
			area += sqrtf( Cross( b - origin, c - origin ).LengthSq() ) * 0.5f;
		}
	}
	return area;
}

PolygonMesh MakeFlatSquares( const std::vector<std::string>& rows )
{
	PolygonMesh mesh;
	const u32   width = static_cast<u32>( rows[0].size() ) + 1;
	for( u32 z = 0; z <= rows.size(); ++z )
	{
		for( u32 x = 0; x < width; ++x )
		{
			mesh.positions.push_back( Vec3( static_cast<float>( x ), 0.0f, -static_cast<float>( z ) ) );
		}
	}
	for( u32 z = 0; z < rows.size(); ++z )
	{
		for( u32 x = 0; x + 1 < width; ++x )
		{
			if( rows[z][x] != '#' )
				continue;

			const u32 vertex = z * width + x;
			AddPolygon( mesh, { vertex, vertex + 1, vertex + width + 1 } );
			AddPolygon( mesh, { vertex, vertex + width + 1, vertex + width } );
		}
	}
	return mesh;
}
} // namespace

TEST( ModelOperationsTests, MergingFlatFacesCutsConcaveShapesIntoConvexPieces )
{
	// Note: Joined they would make an L, which the fan can't draw
	PolygonMesh mesh = MakeFlatSquares( { "##", "#." } );
	ASSERT_EQ( mesh.polygons.size(), 6u );

	EXPECT_GT( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f ), 0u );
	EXPECT_EQ( mesh.polygons.size(), 2u );
	for( const Polygon& polygon : mesh.polygons )
	{
		EXPECT_TRUE( IsConvexAroundUp( mesh, polygon ) );
	}
	EXPECT_NEAR( GetFanArea( mesh ), 3.0f, 1e-5f );
}

TEST( ModelOperationsTests, MergingFlatFacesJoinsARingAroundAHoleInPieces )
{
	// Note: Like a roof around a courtyard, one flat ring that can't be one polygon
	PolygonMesh mesh = MakeFlatSquares( { "#####", "#...#", "#...#", "#####" } );
	ASSERT_EQ( mesh.polygons.size(), 28u );

	EXPECT_GT( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f ), 0u );
	EXPECT_LE( mesh.polygons.size(), 4u );
	for( const Polygon& polygon : mesh.polygons )
	{
		EXPECT_TRUE( IsConvexAroundUp( mesh, polygon ) );
	}
	EXPECT_NEAR( GetFanArea( mesh ), 14.0f, 1e-4f );
}

TEST( ModelOperationsTests, MergingFlatFacesKeepsMirroredTextures )
{
	// Note: Mirrored at the middle, like Sponza's roof tiles, joining would stretch one texture across both
	auto makeSquares = []( bool bMirrored ) {
		PolygonMesh mesh;
		mesh.positions   = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, -1.0f ), Vec3( 1.0f, 0.0f, -1.0f ), Vec3( 2.0f, 0.0f, -1.0f ) };
		const float farU = bMirrored ? 0.0f : 2.0f;
		mesh.uvs         = { Vec2( 0.0f, 0.0f ), Vec2( 1.0f, 0.0f ), Vec2( farU, 0.0f ), Vec2( 0.0f, 1.0f ), Vec2( 1.0f, 1.0f ), Vec2( farU, 1.0f ) };
		mesh.vertices    = { PolygonVertex{ 0, 0 }, PolygonVertex{ 1, 1 }, PolygonVertex{ 4, 4 }, PolygonVertex{ 3, 3 }, PolygonVertex{ 1, 1 }, PolygonVertex{ 2, 2 }, PolygonVertex{ 5, 5 }, PolygonVertex{ 4, 4 } };
		mesh.polygons    = { Polygon{ 0, 4, "" }, Polygon{ 4, 4, "" } };
		return mesh;
	};

	PolygonMesh running = makeSquares( false );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( running, 1.0f, 30.0f ), 1u );
	EXPECT_EQ( running.polygons.size(), 1u );

	PolygonMesh mirrored = makeSquares( true );
	EXPECT_EQ( ModelOperations::MergeFlatFaces( mirrored, 1.0f, 30.0f ), 0u );
	EXPECT_EQ( mirrored.polygons.size(), 2u );
}

TEST( ModelOperationsTests, MergingFlatFacesSmoothsJoinedFacesAgain )
{
	// Note: Smooth shaded to lean at the middle side, like a wall averaged with the walls around it
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, -1.0f ), Vec3( 1.0f, 0.0f, -1.0f ), Vec3( 2.0f, 0.0f, -1.0f ) };
	mesh.normals   = { Vec3::V_Up, Vec3( 0.3f, 1.0f, 0.0f ).Normalized() };
	mesh.vertices  = { PolygonVertex{ 0, PolygonVertex::kNoIndex, 0 }, PolygonVertex{ 1, PolygonVertex::kNoIndex, 1 }, PolygonVertex{ 4, PolygonVertex::kNoIndex, 1 }, PolygonVertex{ 3, PolygonVertex::kNoIndex, 0 }, PolygonVertex{ 1, PolygonVertex::kNoIndex, 1 }, PolygonVertex{ 2, PolygonVertex::kNoIndex, 0 }, PolygonVertex{ 5, PolygonVertex::kNoIndex, 0 }, PolygonVertex{ 4, PolygonVertex::kNoIndex, 1 } };
	mesh.polygons  = { Polygon{ 0, 4, "" }, Polygon{ 4, 4, "" } };

	EXPECT_EQ( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f ), 1u );
	ASSERT_EQ( mesh.polygons.size(), 1u );
	for( u32 vertex = 0; vertex < mesh.polygons[0].vertexCount; ++vertex )
	{
		EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 0, vertex ), Vec3::V_Up, 1e-5f ) ) << "vertex " << vertex;
	}
	EXPECT_EQ( mesh.normals.size(), 1u );
}

TEST( ModelOperationsTests, MergingFlatFacesLeavesAModelWithoutNormalsWithout )
{
	PolygonMesh mesh = MakeFlatSquares( { "##" } );
	EXPECT_GT( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f ), 0u );
	EXPECT_TRUE( mesh.normals.empty() );
}
TEST( ModelOperationsTests, MergingFlatFacesNeverJoinsTwoMeshes )
{
	PolygonMesh squares = MakeFlatSquares( { "##" } );
	PolygonMesh left    = squares;
	PolygonMesh right   = squares;
	left.polygons.resize( 2 );
	right.polygons.erase( right.polygons.begin(), right.polygons.begin() + 2 );
	ModelAsset asset;
	asset.AddMesh( "left", left );
	asset.AddMesh( "right", right );

	EXPECT_EQ( ModelOperations::MergeFlatFaces( asset, 1.0f, 30.0f ), 2u );
	EXPECT_EQ( asset.meshes[0].geometry.polygons.size(), 1u );
	EXPECT_EQ( asset.meshes[1].geometry.polygons.size(), 1u );
	EXPECT_EQ( asset.meshes[1].geometry.polygons[0].vertexCount, 4u );
}
TEST( ModelOperationsTests, MergingFlatFacesDoesNotCreepAlongAGentleCurve )
{
	// Note: Each face bends half a degree from the last, within one degree of its neighbours but not of the start
	PolygonMesh mesh;
	Vec3        point = Vec3::V_Zero;
	for( u32 i = 0; i <= 6; ++i )
	{
		mesh.positions.push_back( point );
		mesh.positions.push_back( point + Vec3( 0.0f, 0.0f, -1.0f ) );
		const float angle = ToRadians( 0.5f * static_cast<float>( i ) );
		point += Vec3( cosf( angle ), sinf( angle ), 0.0f );
	}
	for( u32 i = 0; i < 6; ++i )
	{
		AddPolygon( mesh, { i * 2, i * 2 + 2, i * 2 + 3, i * 2 + 1 } );
	}

	ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f );

	EXPECT_GE( mesh.polygons.size(), 2u );
}

TEST( ModelOperationsTests, MergingFlatFacesCanJoinJustOneGroup )
{
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ), Vec3( 5.0f, 0.0f, 0.0f ), Vec3( 6.0f, 0.0f, 0.0f ), Vec3( 6.0f, 1.0f, 0.0f ), Vec3( 5.0f, 1.0f, 0.0f ) };
	AddPolygon( mesh, { 0, 1, 2 } );
	AddPolygon( mesh, { 0, 2, 3 } );
	AddPolygon( mesh, { 4, 5, 6 } );
	AddPolygon( mesh, { 4, 6, 7 } );

	std::vector<u32> joined;
	EXPECT_EQ( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f, { 3 }, &joined ), 1u );

	ASSERT_EQ( mesh.polygons.size(), 3u );
	EXPECT_EQ( joined, ( std::vector<u32>{ 2 } ) );
	EXPECT_EQ( mesh.polygons[2].vertexCount, 4u );
	EXPECT_EQ( mesh.polygons[0].vertexCount, 3u );
}

TEST( ModelOperationsTests, TriangulatingACubeCutsEachQuadInTwo )
{
	PolygonMesh mesh = MakeCube();
	ModelData   before;
	mesh.BuildModelData( before );

	std::vector<u32> firstTriangles;
	EXPECT_EQ( ModelOperations::Triangulate( mesh, {}, &firstTriangles ), 6u );

	ASSERT_EQ( mesh.polygons.size(), 12u );
	EXPECT_EQ( firstTriangles, ( std::vector<u32>{ 0, 2, 4, 6, 8, 10 } ) );
	for( const Polygon& polygon : mesh.polygons )
	{
		EXPECT_EQ( polygon.vertexCount, 3u );
	}
	EXPECT_EQ( mesh.positions.size(), 8u );

	ModelData after;
	mesh.BuildModelData( after );
	EXPECT_EQ( after.indices, before.indices );
	EXPECT_EQ( after.positions.size(), before.positions.size() );

	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 10, 0 ), Vec3::V_Up, 1e-6f ) );
	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 11, 2 ), Vec3::V_Up, 1e-6f ) );
}

TEST( ModelOperationsTests, TriangulatingOneFaceLeavesTheRest )
{
	PolygonMesh mesh = MakeHexagonalPrism();

	std::vector<u32> firstTriangles;
	EXPECT_EQ( ModelOperations::Triangulate( mesh, { 1 }, &firstTriangles ), 3u );

	ASSERT_EQ( mesh.polygons.size(), 11u );
	EXPECT_EQ( firstTriangles, ( std::vector<u32>{ 1 } ) );
	EXPECT_EQ( mesh.polygons[0].vertexCount, 6u );
	for( u64 triangle = 1; triangle <= 4; ++triangle )
	{
		EXPECT_EQ( mesh.polygons[triangle].vertexCount, 3u );
		EXPECT_EQ( mesh.vertices[mesh.polygons[triangle].firstVertex].position, 0u );
	}
	EXPECT_EQ( mesh.polygons[5].vertexCount, 4u );
}

TEST( ModelOperationsTests, TriangulatingTrianglesChangesNothing )
{
	ModelAsset asset = MakeThreeMeshes();

	EXPECT_EQ( ModelOperations::Triangulate( asset ), 0u );
	EXPECT_EQ( asset.GetTriangleCount(), 4u );
}

TEST( ModelOperationsTests, MergingFlatFacesUndoesTriangulating )
{
	PolygonMesh mesh = MakeCube();
	ModelOperations::Triangulate( mesh );

	EXPECT_EQ( ModelOperations::MergeFlatFaces( mesh, 1.0f, 30.0f ), 6u );
	ASSERT_EQ( mesh.polygons.size(), 6u );
	EXPECT_EQ( mesh.polygons[0].vertexCount, 4u );
}

TEST( ModelOperationsTests, MergeByDistanceJoinsASeam )
{
	// Note: The shared side written twice, as some exporters do
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 2.0f, 1.0f, 0.0f ), Vec3( 1.0f, 1.00001f, 0.0f ) };
	AddPolygon( mesh, { 0, 1, 2, 3 } );
	AddPolygon( mesh, { 4, 5, 6, 7 } );
	ASSERT_EQ( mesh.GetEdges().size(), 8u );

	EXPECT_EQ( ModelOperations::MergeByDistance( mesh, 0.001f, 30.0f ), 2u );

	EXPECT_EQ( mesh.positions.size(), 6u );
	EXPECT_EQ( mesh.polygons.size(), 2u );
	EXPECT_EQ( mesh.GetEdges().size(), 7u );

	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 1, 0 ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( ModelOperationsTests, MergeByDistanceDropsFacesThatCollapse )
{
	ModelAsset   asset = MakeThreeMeshes();
	PolygonMesh& third = asset.meshes[2].geometry;
	third.positions[2] = third.positions[1];

	EXPECT_EQ( ModelOperations::MergeByDistance( asset, 0.001f, 30.0f ), 1u );

	// Note: The third mesh's only face is a line now
	EXPECT_EQ( asset.GetTriangleCount(), 3u );
	EXPECT_TRUE( third.polygons.empty() );
	EXPECT_TRUE( third.positions.empty() );
	EXPECT_EQ( GetMeshNames( asset ), ( std::vector<std::string>{ "first", "second", "third" } ) );
}

TEST( ModelOperationsTests, MergeByDistanceLeavesFarPointsAlone )
{
	PolygonMesh mesh = MakeCube();

	EXPECT_EQ( ModelOperations::MergeByDistance( mesh, 0.5f, 30.0f ), 0u );
	EXPECT_EQ( mesh.positions.size(), 8u );
}

TEST( ModelOperationsTests, RemoveUnusedDropsEveryUnusedStream )
{
	PolygonMesh mesh;
	mesh.positions = { Vec3( 9.0f, 9.0f, 9.0f ), Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	mesh.uvs       = { Vec2( 9.0f, 9.0f ), Vec2( 0.5f, 0.5f ) };
	mesh.normals   = { Vec3::V_Up, Vec3( 0.0f, 0.0f, 1.0f ) };
	AddPolygon( mesh, { 1, 2, 3 }, "", 1 );
	for( PolygonVertex& vertex : mesh.vertices )
	{
		vertex.uv = 1;
	}

	EXPECT_EQ( ModelOperations::RemoveUnused( mesh ), 3u );

	EXPECT_EQ( mesh.positions.size(), 3u );
	EXPECT_EQ( mesh.uvs.size(), 1u );
	EXPECT_EQ( mesh.normals.size(), 1u );
	EXPECT_EQ( mesh.vertices[0].position, 0u );
	EXPECT_EQ( mesh.vertices[0].uv, 0u );
	EXPECT_TRUE( mesh.normals[mesh.vertices[0].normal] == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_EQ( ModelOperations::RemoveUnused( mesh ), 0u );
}

TEST( ModelOperationsTests, SubMeshesFollowTheOrderMaterialsFirstAppear )
{
	const ModelAsset asset = MakeThreeMeshes();

	EXPECT_EQ( asset.meshes[0].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "stone", "wood" } ) );
	EXPECT_EQ( asset.meshes[2].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "metal" } ) );
}

TEST( ModelOperationsTests, RenamingABoneRenamesTheMeshItCarries )
{
	ModelAsset asset = MakeThreeMeshes();

	EXPECT_TRUE( ModelOperations::RenameBone( asset, 1, "middle" ) );
	EXPECT_EQ( GetBoneNames( asset ), ( std::vector<std::string>{ "first", "middle", "third" } ) );
	EXPECT_EQ( GetMeshNames( asset ), ( std::vector<std::string>{ "first", "middle", "third" } ) );

	EXPECT_FALSE( ModelOperations::RenameBone( asset, 1, "middle" ) );
	EXPECT_FALSE( ModelOperations::RenameBone( asset, 5, "missing" ) );
}

TEST( ModelOperationsTests, DeletingABoneDropsTheMeshItCarries )
{
	ModelAsset asset = MakeThreeMeshes();

	ASSERT_TRUE( ModelOperations::DeleteBone( asset, 0 ) );

	EXPECT_EQ( GetBoneNames( asset ), ( std::vector<std::string>{ "second", "third" } ) );
	EXPECT_EQ( asset.bones.size(), 2u );
	ASSERT_EQ( asset.meshes.size(), 2u );
	EXPECT_EQ( asset.meshes[0].bone, 0u );
	EXPECT_EQ( asset.meshes[1].bone, 1u );
	EXPECT_EQ( asset.GetTriangleCount(), 2u );
	EXPECT_TRUE( asset.meshes[0].geometry.positions[0] == Vec3( 20.0f, 0.0f, 0.0f ) );

	EXPECT_EQ( GetBuiltMeshNames( asset ), GetMeshNames( asset ) );
	EXPECT_FALSE( ModelOperations::DeleteBone( asset, 5 ) );
}

TEST( ModelOperationsTests, DeletingABoneKeepsItsChildrenInPlace )
{
	ModelAsset asset                             = MakeThreeMeshes();
	const u32  group                             = asset.AddBone( "group", ModelAsset::kNoIndex, Transform( Vec3( 5.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) );
	asset.skeleton.bones[2].parent               = group;
	asset.skeleton.bones[2].defaultTransform.position = Vec3( 0.0f, 1.0f, 0.0f );
	const Vec3 before                            = GetModelPosition( asset, 2, 0 );
	ASSERT_TRUE( IsClose( before, Vec3( 35.0f, 1.0f, 0.0f ), 1e-5f ) );

	ASSERT_TRUE( ModelOperations::DeleteBone( asset, group ) );

	EXPECT_EQ( asset.skeleton.bones[2].parent, SkeletonData::kNoParent );
	EXPECT_TRUE( IsClose( GetModelPosition( asset, 2, 0 ), before, 1e-5f ) );
}

TEST( ModelOperationsTests, SplittingMovesASubMeshOntoABoneBesideItsMeshes )
{
	ModelAsset asset                                  = MakeThreeMeshes();
	asset.skeleton.bones[0].defaultTransform.position = Vec3( 0.0f, 0.0f, 3.0f );

	const u32 added = ModelOperations::SplitSubMesh( asset, 0, 1 );
	ASSERT_EQ( added, 3u );

	EXPECT_EQ( GetBoneNames( asset ), ( std::vector<std::string>{ "first", "second", "third", "first_wood" } ) );
	ASSERT_EQ( asset.meshes.size(), 4u );
	EXPECT_EQ( asset.meshes[3].name, "first_wood" );
	EXPECT_EQ( asset.meshes[3].bone, added );
	EXPECT_EQ( asset.meshes[3].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "wood" } ) );
	EXPECT_EQ( asset.meshes[0].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "stone" } ) );

	EXPECT_EQ( asset.meshes[0].geometry.positions.size(), 3u );
	EXPECT_EQ( asset.meshes[3].geometry.positions.size(), 3u );
	EXPECT_TRUE( IsClose( GetModelPosition( asset, 3, 0 ), Vec3( 10.0f, 0.0f, 3.0f ), 1e-5f ) );
	EXPECT_EQ( GetBuiltMeshNames( asset ), GetMeshNames( asset ) );

	EXPECT_EQ( ModelOperations::SplitSubMesh( asset, 3, 0 ), ModelAsset::kNoIndex );
	EXPECT_EQ( ModelOperations::SplitSubMesh( asset, 9, 0 ), ModelAsset::kNoIndex );
}

TEST( ModelOperationsTests, ASplitBoneSitsUnderTheSameParentAsItsMeshesBone )
{
	ModelAsset asset               = MakeThreeMeshes();
	const u32  group               = asset.AddBone( "group", ModelAsset::kNoIndex, Transform() );
	asset.skeleton.bones[0].parent = group;
	asset.bones[0].bBound          = true;

	const u32 added = ModelOperations::SplitSubMesh( asset, 0, 1 );
	ASSERT_NE( added, ModelAsset::kNoIndex );
	EXPECT_EQ( asset.skeleton.bones[added].parent, group );
	EXPECT_TRUE( asset.bones[added].bBound );
	EXPECT_EQ( asset.skeleton.bones[2].name, "third" );
}

TEST( ModelOperationsTests, ChangingTheMaterialJoinsAnotherSubMeshUsingIt )
{
	ModelAsset asset = MakeThreeMeshes();

	ASSERT_TRUE( ModelOperations::SetMaterialSlot( asset.meshes[0].geometry, 1, "stone" ) );
	EXPECT_EQ( asset.meshes[0].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "stone" } ) );

	ASSERT_TRUE( ModelOperations::SetMaterialSlot( asset.meshes[2].geometry, 0, "" ) );
	EXPECT_EQ( asset.meshes[2].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "" } ) );

	EXPECT_FALSE( ModelOperations::SetMaterialSlot( asset.meshes[2].geometry, 0, "" ) );
	EXPECT_FALSE( ModelOperations::SetMaterialSlot( asset.meshes[0].geometry, 4, "wood" ) );
}

TEST( ModelOperationsTests, TransformingTheModelMovesEveryMeshWhereverItsBoneIs )
{
	ModelAsset asset                                  = MakeThreeMeshes();
	asset.skeleton.bones[1].defaultTransform.position = Vec3( 0.0f, 5.0f, 0.0f );

	ModelOperations::Transform( asset, Transform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ).ToMatrix44() );

	EXPECT_TRUE( IsClose( GetModelPosition( asset, 0, 1 ), Vec3( 2.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetModelPosition( asset, 1, 1 ), Vec3( 42.0f, 10.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( asset.skeleton.bones[1].defaultTransform.position == Vec3( 0.0f, 5.0f, 0.0f ) );
}

namespace
{
AnimationClip::Channel MakeChannel( u32 bone, AnimationClip::Target target )
{
	AnimationClip::Channel channel;
	channel.bone   = bone;
	channel.target = target;
	return channel;
}

// Note: The first mesh skinned to its own bone and a joint under it, bone 3, which the clip turns, and the third
// mesh's bone moved by the clip
ModelAsset MakeSkinnedMeshes()
{
	ModelAsset asset = MakeThreeMeshes();
	const u32  bone  = asset.AddBone( "bone", 0, Transform(), true );

	PolygonMesh& first    = asset.meshes[0].geometry;
	asset.meshes[0].skin  = { { ModelAsset::SkinBone{ 0 }, ModelAsset::SkinBone{ bone } } };
	first.weights.assign( first.positions.size(), { VertexWeight{ 0, 0.5f }, VertexWeight{ 1, 0.5f } } );
	first.weights[5] = { VertexWeight{ 1, 1.0f } };

	AnimationClip clip;
	clip.layers = { AnimationClip::Layer{ "BaseLayer", { MakeChannel( bone, AnimationClip::Target::Rotation ), MakeChannel( 2, AnimationClip::Target::Position ) } } };
	asset.animationLib.clips = { clip };
	return asset;
}
} // namespace

TEST( ModelOperationsTests, RemovingUnusedPositionsKeepsTheirWeights )
{
	PolygonMesh mesh = MakeTriangleGeometry( 0.0f, "" );
	mesh.positions.insert( mesh.positions.begin(), Vec3( 9.0f, 9.0f, 9.0f ) );
	for( PolygonVertex& vertex : mesh.vertices )
	{
		++vertex.position;
	}
	mesh.weights = { { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 1, 1.0f } }, { VertexWeight{ 2, 1.0f } }, { VertexWeight{ 3, 1.0f } } };

	EXPECT_EQ( ModelOperations::RemoveUnused( mesh ), 1u );
	ASSERT_EQ( mesh.weights.size(), 3u );
	EXPECT_EQ( mesh.weights[0][0].bone, 1u );
	EXPECT_EQ( mesh.weights[2][0].bone, 3u );
}

TEST( ModelOperationsTests, DeletingAJointLeavesItsSkinAndAnimation )
{
	ModelAsset asset = MakeSkinnedMeshes();
	ASSERT_TRUE( ModelOperations::DeleteBone( asset, 3 ) );

	const ModelAsset::Mesh& first = asset.meshes[0];
	ASSERT_EQ( first.skin.bones.size(), 1u );
	EXPECT_EQ( first.skin.bones[0].bone, 0u );
	ASSERT_EQ( first.geometry.weights[0].size(), 1u );
	EXPECT_FLOAT_EQ( first.geometry.weights[0][0].weight, 1.0f );
	EXPECT_TRUE( first.geometry.weights[5].empty() );

	const std::vector<AnimationClip::Channel>& channels = asset.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].bone, 2u );
}

TEST( ModelOperationsTests, DeletingBonesMovesTheIndicesAfterThem )
{
	ModelAsset asset = MakeSkinnedMeshes();
	ASSERT_TRUE( ModelOperations::DeleteBone( asset, 1 ) );
	EXPECT_EQ( asset.meshes[0].skin.bones[1].bone, 2u );
	EXPECT_EQ( asset.skeleton.bones[2].parent, 0u );
	EXPECT_EQ( asset.animationLib.clips[0].layers[0].channels[0].bone, 2u );
	EXPECT_EQ( asset.animationLib.clips[0].layers[0].channels[1].bone, 1u );

	// Note: The skinned mesh goes with its bone, the joint under it moves up to the root
	ASSERT_TRUE( ModelOperations::DeleteBone( asset, 0 ) );
	EXPECT_EQ( GetMeshNames( asset ), ( std::vector<std::string>{ "third" } ) );
	EXPECT_EQ( asset.skeleton.bones[1].parent, SkeletonData::kNoParent );
}

TEST( ModelOperationsTests, SplittingASkinnedMeshSkinsBothPartsAndCopiesItsBonesKeys )
{
	ModelAsset asset = MakeSkinnedMeshes();
	asset.animationLib.clips[0].layers[0].channels.push_back( MakeChannel( 0, AnimationClip::Target::Scale ) );

	const u32 added = ModelOperations::SplitSubMesh( asset, 0, 1 );
	ASSERT_EQ( added, 4u );

	const ModelAsset::Mesh& split = asset.meshes.back();
	ASSERT_EQ( split.skin.bones.size(), 2u );
	EXPECT_EQ( split.skin.bones[1].bone, 3u );
	ASSERT_EQ( split.geometry.weights.size(), 3u );
	EXPECT_EQ( split.geometry.weights[2].size(), 1u );
	EXPECT_EQ( asset.meshes[0].geometry.weights.size(), 3u );

	const std::vector<AnimationClip::Channel>& channels = asset.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 4u );
	EXPECT_EQ( channels[3].bone, added );
	EXPECT_EQ( channels[3].target, AnimationClip::Target::Scale );
}

namespace
{
// Note: The joint up at 1, 2 with a tip 1 above it, every bone bound where it is
ModelAsset MakeBoundMeshes()
{
	ModelAsset asset                                  = MakeSkinnedMeshes();
	asset.skeleton.bones[3].defaultTransform.position = Vec3( 1.0f, 2.0f, 0.0f );
	asset.AddBone( "tip", 3, Transform( Vec3( 0.0f, 1.0f, 0.0f ), Quat(), Vec3::V_One ), true );

	for( u32 bone = 0; bone < asset.GetBoneCount(); ++bone )
	{
		asset.bones[bone].bBound     = true;
		asset.bones[bone].bindMatrix = asset.GetBoneMatrix( bone );
	}
	for( ModelAsset::SkinBone& bone : asset.meshes[0].skin.bones )
	{
		bone.boneBindMatrix = asset.bones[bone.bone].bindMatrix;
		bone.meshBindMatrix = bone.boneBindMatrix.Inverse() * asset.GetMeshMatrix( 0 );
	}
	return asset;
}

Matrix44 MakeTranslation( const Vec3& offset )
{
	return Transform( offset, Quat(), Vec3::V_One ).ToMatrix44();
}

bool IsCloseMatrix( const Matrix44& a, const Matrix44& b )
{
	for( int column = 0; column < 4; ++column )
	{
		if( !IsClose( a.col[column], b.col[column], 1e-4f ) )
			return false;
	}
	return true;
}

std::vector<Vec3> GetRestPositions( const ModelData& data )
{
	Skeleton skeleton;
	data.animationLib.Sample( nullptr, 0.0, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	const SkeletonPose pose = BuildTestPose( skeleton, data.palette );

	std::vector<Vec3> positions;
	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		Vec3 posed = Vec3::V_Zero;
		for( int i = 0; i < 4; ++i )
		{
			const float weight = ( &data.boneWeights[vertex].x )[i];
			posed += Vec3( pose.matrices[data.boneIndices[vertex][i]] * Vec4( data.positions[vertex], 1.0f ) ) * Scalar( weight );
		}
		positions.push_back( posed );
	}
	return positions;
}
} // namespace

TEST( ModelOperationsTests, MovingAGroupMovesItsChildrenAlong )
{
	ModelAsset asset                                  = MakeThreeMeshes();
	asset.skeleton.rootMatrix                         = Transform( Vec3::V_Zero, Quat(), Vec3( 0.5f, 0.5f, 0.5f ) ).ToMatrix44();
	const u32 group                                   = asset.AddBone( "group", ModelAsset::kNoIndex, Transform() );
	asset.skeleton.bones[2].parent                    = group;
	asset.skeleton.bones[2].defaultTransform.position = Vec3( 0.0f, 1.0f, 0.0f );

	ASSERT_TRUE( ModelOperations::SetBoneModelMatrix( asset, group, asset.skeleton.rootMatrix * MakeTranslation( Vec3( 5.0f, 3.0f, 0.0f ) ) ) );
	EXPECT_TRUE( IsClose( asset.skeleton.bones[group].defaultTransform.position, Vec3( 5.0f, 3.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Vec3( asset.GetBoneMatrix( 2 ).col[3] ), Vec3( 2.5f, 2.0f, 0.0f ), 1e-5f ) );
	EXPECT_FALSE( ModelOperations::SetBoneModelMatrix( asset, 9, Matrix44() ) );
}

TEST( ModelOperationsTests, MovingABoundBoneMovesItsBindAndKeepsTheMesh )
{
	ModelAsset asset = MakeBoundMeshes();
	ModelData  before;
	asset.BuildModelData( before );
	const ModelAsset::SkinBone oldBone = asset.meshes[0].skin.bones[1];
	const Matrix44             oldMesh = asset.meshes[0].skin.bones[0].boneBindMatrix;
	const Matrix44             oldTip  = asset.bones[4].bindMatrix;
	const Matrix44             target  = MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ) * asset.GetBoneMatrix( 3 );

	ASSERT_TRUE( ModelOperations::SetBoneModelMatrix( asset, 3, target ) );
	EXPECT_TRUE( IsCloseMatrix( asset.bones[3].bindMatrix, target ) );
	EXPECT_TRUE( IsCloseMatrix( asset.bones[4].bindMatrix, MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ) * oldTip ) );
	EXPECT_TRUE( IsCloseMatrix( asset.meshes[0].skin.bones[0].boneBindMatrix, oldMesh ) );

	const ModelAsset::SkinBone& bone = asset.meshes[0].skin.bones[1];
	EXPECT_TRUE( IsCloseMatrix( bone.boneBindMatrix, target ) );
	EXPECT_TRUE( IsCloseMatrix( bone.boneBindMatrix * bone.meshBindMatrix, oldBone.boneBindMatrix * oldBone.meshBindMatrix ) );

	// Note: Its rest matched its bind, so it still does
	EXPECT_TRUE( IsCloseMatrix( asset.GetBoneMatrix( 3 ), target ) );
	ModelData after;
	asset.BuildModelData( after );
	ASSERT_EQ( after.positions.size(), before.positions.size() );
	const std::vector<Vec3> posed = GetRestPositions( after );
	for( u64 vertex = 0; vertex < after.positions.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( after.positions[vertex], before.positions[vertex], 1e-5f ) ) << vertex;
		EXPECT_TRUE( IsClose( posed[vertex], after.positions[vertex], 1e-4f ) ) << vertex;
	}
}

TEST( ModelOperationsTests, MovingABoneBoundElsewhereKeepsItsRest )
{
	// Note: The bone's rest is an animation's first frame, away from where it was bound
	ModelAsset asset            = MakeBoundMeshes();
	asset.bones[3].bindMatrix   = MakeTranslation( Vec3( 0.0f, 9.0f, 0.0f ) );
	const Transform rest        = asset.skeleton.bones[3].defaultTransform;

	ASSERT_TRUE( ModelOperations::SetBoneModelMatrix( asset, 3, MakeTranslation( Vec3( 0.0f, 10.0f, 0.0f ) ) ) );
	EXPECT_TRUE( asset.skeleton.bones[3].defaultTransform.position == rest.position );
	EXPECT_TRUE( IsCloseMatrix( asset.bones[3].bindMatrix, MakeTranslation( Vec3( 0.0f, 10.0f, 0.0f ) ) ) );
}

TEST( ModelOperationsTests, AddedBonesAreNamedLikeBlenderAndSitInTheirParent )
{
	ModelAsset asset = MakeBoundMeshes();
	const u32  root  = ModelOperations::AddBone( asset, ModelAsset::kNoIndex, MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) ) );
	const u32  child = ModelOperations::AddBone( asset, root, MakeTranslation( Vec3( 1.0f, 2.0f, 0.0f ) ) );
	ASSERT_EQ( child, root + 1 );
	EXPECT_EQ( asset.skeleton.bones[root].name, "Bone" );
	EXPECT_EQ( asset.skeleton.bones[child].name, "Bone.001" );
	EXPECT_TRUE( asset.bones[child].bJoint );
	EXPECT_EQ( asset.skeleton.bones[child].parent, root );
	EXPECT_TRUE( IsClose( asset.skeleton.bones[child].defaultTransform.position, Vec3( 0.0f, 2.0f, 0.0f ), 1e-5f ) );

	EXPECT_TRUE( asset.bones[child].bBound );
	EXPECT_TRUE( IsCloseMatrix( asset.bones[child].bindMatrix, MakeTranslation( Vec3( 1.0f, 2.0f, 0.0f ) ) ) );
	EXPECT_EQ( ModelOperations::AddBone( asset, 99, Matrix44() ), ModelAsset::kNoIndex );
}

TEST( ModelOperationsTests, ABoneAddedToAModelWithoutBoundBonesIsntBound )
{
	ModelAsset asset = MakeThreeMeshes();
	const u32  bone  = ModelOperations::AddBone( asset, 0, MakeTranslation( Vec3( 3.0f, 0.0f, 0.0f ) ) );
	EXPECT_FALSE( asset.bones[bone].bBound );
	EXPECT_TRUE( IsCloseMatrix( asset.GetBoneMatrix( bone ), MakeTranslation( Vec3( 3.0f, 0.0f, 0.0f ) ) ) );
}

TEST( ModelOperationsTests, SettingAWeightScalesTheOtherBonesToMakeUpTheRest )
{
	ModelAsset asset = MakeBoundMeshes();
	ASSERT_TRUE( ModelOperations::SetBoneWeight( asset, 0, { 0, 1 }, 3, 0.8f ) );
	const std::vector<VertexWeight>& weights = asset.meshes[0].geometry.weights[0];
	ASSERT_EQ( weights.size(), 2u );
	EXPECT_FLOAT_EQ( weights[0].weight, 0.2f );
	EXPECT_EQ( weights[1].bone, 1u );
	EXPECT_FLOAT_EQ( weights[1].weight, 0.8f );
	EXPECT_FALSE( ModelOperations::SetBoneWeight( asset, 0, { 0, 1 }, 3, 0.8f ) );

	ASSERT_TRUE( ModelOperations::SetBoneWeight( asset, 0, { 0 }, 3, 0.0f ) );
	ASSERT_EQ( asset.meshes[0].geometry.weights[0].size(), 1u );
	EXPECT_FLOAT_EQ( asset.meshes[0].geometry.weights[0][0].weight, 1.0f );
	EXPECT_FALSE( ModelOperations::SetBoneWeight( asset, 0, { 0 }, 9, 1.0f ) );
	EXPECT_FALSE( ModelOperations::SetBoneWeight( asset, 7, { 0 }, 3, 1.0f ) );
}

TEST( ModelOperationsTests, AssigningANewBoneAddsItToTheSkinBoundWhereItIs )
{
	ModelAsset                 asset    = MakeBoundMeshes();
	const ModelAsset::SkinBone existing = asset.meshes[0].skin.bones[0];
	ASSERT_TRUE( ModelOperations::SetBoneWeight( asset, 0, { 5 }, 4, 1.0f ) );
	ASSERT_EQ( asset.meshes[0].skin.bones.size(), 3u );
	const ModelAsset::SkinBone& tip = asset.meshes[0].skin.bones[2];
	EXPECT_EQ( tip.bone, 4u );
	EXPECT_TRUE( IsCloseMatrix( tip.boneBindMatrix, asset.bones[4].bindMatrix ) );
	EXPECT_TRUE( IsCloseMatrix( tip.boneBindMatrix * tip.meshBindMatrix, existing.boneBindMatrix * existing.meshBindMatrix ) );
	ASSERT_EQ( asset.meshes[0].geometry.weights[5].size(), 1u );
	EXPECT_EQ( asset.meshes[0].geometry.weights[5][0].bone, 2u );

	EXPECT_FALSE( ModelOperations::SetBoneWeight( asset, 0, { 5 }, 2, 0.0f ) );
	EXPECT_EQ( asset.meshes[0].skin.bones.size(), 3u );
}

// Note: Any of these inverting a squashed matrix would fail the test with an assert
TEST( ModelOperationsTests, SquashedBonesAreRefusedRatherThanInverted )
{
	const Matrix44 flat = Transform( Vec3::V_Zero, Quat(), Vec3( 1.0f, 0.0f, 1.0f ) ).ToMatrix44();

	ModelAsset asset = MakeBoundMeshes();
	EXPECT_FALSE( ModelOperations::SetBoneModelMatrix( asset, 3, flat ) );

	// Note: The tip's parent, then the tip itself, squashed where they are and where they were bound
	asset.skeleton.bones[3].defaultTransform.scale = Vec3( 1.0f, 0.0f, 1.0f );
	asset.bones[3].bindMatrix                      = asset.GetBoneMatrix( 3 );
	EXPECT_FALSE( ModelOperations::SetBoneModelMatrix( asset, 4, MakeTranslation( Vec3( 0.0f, 5.0f, 0.0f ) ) ) );
	EXPECT_EQ( ModelOperations::AddBone( asset, 3, MakeTranslation( Vec3( 0.0f, 5.0f, 0.0f ) ) ), ModelAsset::kNoIndex );

	asset.bones[4].bindMatrix = flat;
	EXPECT_FALSE( ModelOperations::SetBoneWeight( asset, 0, { 5 }, 4, 1.0f ) );
	EXPECT_EQ( asset.meshes[0].skin.bones.size(), 2u );

	ModelData data;
	asset.BuildModelData( data );
	EXPECT_FALSE( data.skeletonData.IsEmpty() );
}

TEST( ModelOperationsTests, TransformingLeavesASquashedBoneAsItIs )
{
	ModelAsset asset                               = MakeThreeMeshes();
	asset.skeleton.bones[1].defaultTransform.scale = Vec3( 1.0f, 0.0f, 1.0f );
	const PolygonMesh squashed                     = asset.meshes[1].geometry;

	ModelOperations::Transform( asset, MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) ) );
	EXPECT_TRUE( asset.meshes[1].geometry.positions == squashed.positions );
	EXPECT_FALSE( asset.meshes[0].geometry.positions == MakeThreeMeshes().meshes[0].geometry.positions );
}

TEST( ModelOperationsTests, AssigningABoneToAnUnskinnedMeshGivesItASkin )
{
	ModelAsset asset = MakeBoundMeshes();
	ASSERT_TRUE( ModelOperations::SetBoneWeight( asset, 1, { 0 }, 3, 1.0f ) );
	const ModelAsset::Mesh& second = asset.meshes[1];
	ASSERT_EQ( second.skin.bones.size(), 1u );
	EXPECT_TRUE( IsCloseMatrix( second.skin.bones[0].boneBindMatrix * second.skin.bones[0].meshBindMatrix, asset.GetMeshMatrix( 1 ) ) );
	EXPECT_EQ( second.geometry.weights.size(), second.geometry.positions.size() );

	ModelData data;
	asset.BuildModelData( data );
	Skeleton skeleton;
	data.animationLib.Sample( nullptr, 0.0, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	for( const Matrix44& matrix : BuildTestPose( skeleton, data.palette ).matrices )
	{
		EXPECT_TRUE( IsCloseMatrix( matrix, Matrix44() ) );
	}
}

TEST( ModelOperationsTests, NormalizingMakesWeightsAddUpToOne )
{
	ModelAsset asset                       = MakeBoundMeshes();
	asset.meshes[0].geometry.weights[0]    = { VertexWeight{ 0, 0.2f }, VertexWeight{ 1, 0.2f }, VertexWeight{ 1, 0.0f } };
	ASSERT_TRUE( ModelOperations::NormalizeWeights( asset, 0, { 0, 1 } ) );
	ASSERT_EQ( asset.meshes[0].geometry.weights[0].size(), 2u );
	EXPECT_FLOAT_EQ( asset.meshes[0].geometry.weights[0][0].weight, 0.5f );
	EXPECT_FALSE( ModelOperations::NormalizeWeights( asset, 0, { 0, 1 } ) );
	EXPECT_FALSE( ModelOperations::NormalizeWeights( asset, 7, { 0 } ) );
}

namespace
{
constexpr i64 kSecond = AnimationClip::kTicksPerSecond;

ModelAsset MakeClipMeshes()
{
	ModelAsset    asset = MakeThreeMeshes();
	AnimationClip clip;
	clip.name = "wave";
	clip.stop = kSecond;
	clip.layers.push_back( AnimationClip::Layer{ "BaseLayer" } );
	asset.animationLib.clips.push_back( clip );
	return asset;
}

Transform GetPosedLocal( const ModelAsset& asset, u32 bone, double seconds )
{
	Skeleton skeleton;
	asset.animationLib.Sample( &asset.animationLib.clips[0], seconds, asset.skeleton, skeleton );
	return skeleton.GetLocalTransform( bone );
}

Vec3 GetPosedPosition( const ModelAsset& asset, u32 bone, double seconds )
{
	ModelData data;
	asset.BuildModelData( data );
	Skeleton skeleton;
	data.animationLib.Sample( &data.animationLib.clips[0], seconds, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	return Vec3( skeleton.GetObjectMatrix( bone ).col[3] );
}
} // namespace

TEST( ModelOperationsTests, AutoKeyKeysOnlyWhatChangedAndKeepsTheStart )
{
	ModelAsset asset = MakeClipMeshes();
	const Vec3 rest  = asset.skeleton.bones[1].defaultTransform.position;
	Transform  local = asset.skeleton.bones[1].defaultTransform;
	local.position   = rest + Vec3( 0.0f, 3.0f, 0.0f );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( asset, 0, 1, kSecond / 2, local ) );

	const std::vector<AnimationClip::Channel>& channels = asset.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].target, AnimationClip::Target::Position );
	EXPECT_EQ( channels[0].bone, 1u );
	ASSERT_TRUE( channels[0].curves[1].has_value() );
	ASSERT_EQ( channels[0].curves[1]->keys.size(), 2u );
	EXPECT_EQ( channels[0].curves[1]->keys[0].time, 0 );
	EXPECT_EQ( channels[0].curves[1]->keys[1].time, kSecond / 2 );

	EXPECT_TRUE( IsClose( GetPosedPosition( asset, 1, 0.0 ), Vec3( asset.GetBoneMatrix( 1 ).col[3] ), 1e-4f ) );
	EXPECT_TRUE( IsClose( GetPosedPosition( asset, 1, 0.5 ), Vec3( asset.GetBoneMatrix( 1 ).col[3] ) + Vec3( 0.0f, 3.0f, 0.0f ), 1e-4f ) );

	local.position = rest + Vec3( 0.0f, 4.0f, 0.0f );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( asset, 0, 1, kSecond / 2, local ) );
	EXPECT_EQ( asset.animationLib.clips[0].layers[0].channels[0].curves[1]->keys.size(), 2u );
	EXPECT_FALSE( ModelOperations::KeyBoneTransform( asset, 0, 1, kSecond / 2, local ) );
	EXPECT_FALSE( ModelOperations::KeyBoneTransform( asset, 3, 1, 0, local ) );
	EXPECT_FALSE( ModelOperations::KeyBoneTransform( asset, 0, 9, 0, local ) );
}

TEST( ModelOperationsTests, SetKeyKeysEverythingAsItIs )
{
	ModelAsset asset = MakeClipMeshes();
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( asset, 0, 2, kSecond, asset.skeleton.bones[2].defaultTransform, true ) );
	EXPECT_EQ( asset.animationLib.clips[0].layers[0].channels.size(), 3u );
	EXPECT_EQ( ModelOperations::GetKeyTimes( asset.animationLib.clips[0], 2 ), ( std::vector<i64>{ 0, kSecond } ) );
	EXPECT_TRUE( ModelOperations::GetKeyTimes( asset.animationLib.clips[0], 1 ).empty() );
}

TEST( ModelOperationsTests, KeyedRotationsTakeTheNearestTurn )
{
	// Note: Keyed to -5 after -10, so it turns 5 rather than the long way
	ModelAsset asset = MakeClipMeshes();
	Transform  local = asset.skeleton.bones[1].defaultTransform;
	local.rotation   = QuatFromEuler( Vec3( 0.0f, 350.0f, 0.0f ) );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( asset, 0, 1, 0, local ) );
	local.rotation = QuatFromEuler( Vec3( 0.0f, -5.0f, 0.0f ) );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( asset, 0, 1, kSecond, local ) );

	const AnimationClip::Channel& rotation = asset.animationLib.clips[0].layers[0].channels[0];
	ASSERT_EQ( rotation.target, AnimationClip::Target::Rotation );
	EXPECT_EQ( rotation.rotationOrder, EulerOrder::XYZ );
	const AnimationClip::Curve& yCurve = *rotation.curves[1];
	ASSERT_EQ( yCurve.keys.size(), 2u );
	EXPECT_NEAR( yCurve.keys[1].value - yCurve.keys[0].value, 5.0f, 1e-2f );
}

TEST( ModelOperationsTests, KeyingARotationKeepsTheOrderItIsAnimatedIn )
{
	ModelAsset             asset    = MakeClipMeshes();
	AnimationClip::Channel rotation = MakeChannel( 1, AnimationClip::Target::Rotation );
	rotation.rotationOrder          = EulerOrder::ZYX;
	asset.animationLib.clips[0].layers[0].channels.push_back( rotation );

	Transform local = asset.skeleton.bones[1].defaultTransform;
	local.rotation  = QuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( asset, 0, 1, kSecond / 2, local ) );

	const std::vector<AnimationClip::Channel>& channels = asset.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].rotationOrder, EulerOrder::ZYX );
	const Quat posed = GetPosedLocal( asset, 1, 0.5 ).rotation;
	for( const Vec3& axis : { Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) } )
	{
		EXPECT_TRUE( IsClose( posed.Rotate( axis ), local.rotation.Rotate( axis ), 1e-4f ) );
	}
}

TEST( ModelOperationsTests, KeysCanBeDeletedAndMoved )
{
	ModelAsset asset = MakeClipMeshes();
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( asset, 0, 1, kSecond / 2, asset.skeleton.bones[1].defaultTransform, true ) );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( asset, 0, 2, kSecond / 2, asset.skeleton.bones[2].defaultTransform, true ) );

	const AnimationClip& clip = asset.animationLib.clips[0];
	ASSERT_TRUE( ModelOperations::MoveKeys( asset, 0, 1, kSecond / 2, kSecond / 4 ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clip, 1 ), ( std::vector<i64>{ 0, kSecond / 4 } ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clip, 2 ), ( std::vector<i64>{ 0, kSecond / 2 } ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clip, ModelAsset::kNoIndex ), ( std::vector<i64>{ 0, kSecond / 4, kSecond / 2 } ) );

	ASSERT_TRUE( ModelOperations::MoveKeys( asset, 0, 1, kSecond / 4, 0 ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clip, 1 ), ( std::vector<i64>{ 0 } ) );
	EXPECT_FALSE( ModelOperations::MoveKeys( asset, 0, 1, kSecond / 4, 0 ) );

	ASSERT_TRUE( ModelOperations::DeleteKeys( asset, 0, ModelAsset::kNoIndex, 0 ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clip, ModelAsset::kNoIndex ), ( std::vector<i64>{ kSecond / 2 } ) );
	EXPECT_FALSE( ModelOperations::DeleteKeys( asset, 0, ModelAsset::kNoIndex, 0 ) );
	EXPECT_FALSE( ModelOperations::DeleteKeys( asset, 4, ModelAsset::kNoIndex, 0 ) );
}
