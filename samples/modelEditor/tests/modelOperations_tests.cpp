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

ModelAsset MakeThreeNodes()
{
	PolygonMesh first = MakeTriangleGeometry( 0.0f, "stone" );
	first.positions.insert( first.positions.end(), { Vec3( 10.0f, 0.0f, 0.0f ), Vec3( 11.0f, 0.0f, 0.0f ), Vec3( 10.0f, 1.0f, 0.0f ) } );
	AddPolygon( first, { 3, 4, 5 }, "wood" );

	ModelAsset asset;
	asset.AddNode( "first", first );
	asset.AddNode( "second", MakeTriangleGeometry( 20.0f, "stone" ) );
	asset.AddNode( "third", MakeTriangleGeometry( 30.0f, "metal" ) );
	return asset;
}

std::vector<std::string> GetNodeNames( const ModelAsset& asset )
{
	std::vector<std::string> names;
	for( const ModelAsset::Node& node : asset.nodes )
	{
		names.push_back( node.name );
	}
	return names;
}

const PolygonMesh& GetNodeGeometry( const ModelAsset& asset, u64 nodeIndex )
{
	return asset.geometries[asset.nodes[nodeIndex].geometry];
}

Vec3 GetModelPosition( const ModelAsset& asset, u32 nodeIndex, u32 position )
{
	return Vec3( asset.GetModelMatrix( nodeIndex ) * Vec4( GetNodeGeometry( asset, nodeIndex ).positions[position], 1.0f ) );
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
TEST( ModelOperationsTests, MergingFlatFacesNeverJoinsTwoNodes )
{
	PolygonMesh squares = MakeFlatSquares( { "##" } );
	PolygonMesh left    = squares;
	PolygonMesh right   = squares;
	left.polygons.resize( 2 );
	right.polygons.erase( right.polygons.begin(), right.polygons.begin() + 2 );
	ModelAsset asset;
	asset.AddNode( "left", left );
	asset.AddNode( "right", right );

	EXPECT_EQ( ModelOperations::MergeFlatFaces( asset, 1.0f, 30.0f ), 2u );
	EXPECT_EQ( asset.geometries[0].polygons.size(), 1u );
	EXPECT_EQ( asset.geometries[1].polygons.size(), 1u );
	EXPECT_EQ( asset.geometries[1].polygons[0].vertexCount, 4u );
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
	ModelAsset asset = MakeThreeNodes();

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
	ModelAsset asset                 = MakeThreeNodes();
	asset.geometries[2].positions[2] = asset.geometries[2].positions[1];

	EXPECT_EQ( ModelOperations::MergeByDistance( asset, 0.001f, 30.0f ), 1u );

	// Note: The third node's only face is a line now
	EXPECT_EQ( asset.GetTriangleCount(), 3u );
	EXPECT_TRUE( asset.geometries[2].polygons.empty() );
	EXPECT_TRUE( asset.geometries[2].positions.empty() );
	EXPECT_EQ( GetNodeNames( asset ), ( std::vector<std::string>{ "first", "second", "third" } ) );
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
	const ModelAsset asset = MakeThreeNodes();

	EXPECT_EQ( asset.geometries[0].GetMaterialSlots(), ( std::vector<std::string>{ "stone", "wood" } ) );
	EXPECT_EQ( asset.geometries[2].GetMaterialSlots(), ( std::vector<std::string>{ "metal" } ) );
}

TEST( ModelOperationsTests, RenamingChangesOnlyTheName )
{
	ModelAsset asset = MakeThreeNodes();

	EXPECT_TRUE( ModelOperations::RenameNode( asset, 1, "middle" ) );
	EXPECT_EQ( GetNodeNames( asset ), ( std::vector<std::string>{ "first", "middle", "third" } ) );

	EXPECT_FALSE( ModelOperations::RenameNode( asset, 1, "middle" ) );
	EXPECT_FALSE( ModelOperations::RenameNode( asset, 5, "missing" ) );
}

TEST( ModelOperationsTests, DeletingANodeDropsItsGeometry )
{
	ModelAsset asset = MakeThreeNodes();

	ASSERT_TRUE( ModelOperations::DeleteNode( asset, 0 ) );

	EXPECT_EQ( GetNodeNames( asset ), ( std::vector<std::string>{ "second", "third" } ) );
	EXPECT_EQ( asset.geometries.size(), 2u );
	EXPECT_EQ( asset.GetTriangleCount(), 2u );
	EXPECT_TRUE( GetNodeGeometry( asset, 0 ).positions[0] == Vec3( 20.0f, 0.0f, 0.0f ) );

	EXPECT_EQ( GetBuiltMeshNames( asset ), GetNodeNames( asset ) );
	EXPECT_FALSE( ModelOperations::DeleteNode( asset, 5 ) );
}

TEST( ModelOperationsTests, DeletingANodeKeepsItsChildrenInPlace )
{
	ModelAsset       asset = MakeThreeNodes();
	ModelAsset::Node group;
	group.name               = "group";
	group.transform.position = Vec3( 5.0f, 0.0f, 0.0f );
	asset.nodes.push_back( group );
	asset.nodes[2].parent             = 3;
	asset.nodes[2].transform.position = Vec3( 0.0f, 1.0f, 0.0f );
	const Vec3 before                 = GetModelPosition( asset, 2, 0 );
	ASSERT_TRUE( IsClose( before, Vec3( 35.0f, 1.0f, 0.0f ), 1e-5f ) );

	ASSERT_TRUE( ModelOperations::DeleteNode( asset, 3 ) );

	EXPECT_EQ( asset.nodes[2].parent, ModelAsset::Node::kNoIndex );
	EXPECT_TRUE( IsClose( GetModelPosition( asset, 2, 0 ), before, 1e-5f ) );
}

TEST( ModelOperationsTests, SplittingMovesASubMeshIntoItsOwnNode )
{
	ModelAsset asset                  = MakeThreeNodes();
	asset.nodes[0].transform.position = Vec3( 0.0f, 0.0f, 3.0f );

	ASSERT_TRUE( ModelOperations::SplitSubMesh( asset, 0, 1 ) );

	EXPECT_EQ( GetNodeNames( asset ), ( std::vector<std::string>{ "first", "first_wood", "second", "third" } ) );
	EXPECT_EQ( GetNodeGeometry( asset, 1 ).GetMaterialSlots(), ( std::vector<std::string>{ "wood" } ) );
	EXPECT_EQ( GetNodeGeometry( asset, 0 ).GetMaterialSlots(), ( std::vector<std::string>{ "stone" } ) );

	EXPECT_EQ( GetNodeGeometry( asset, 0 ).positions.size(), 3u );
	EXPECT_EQ( GetNodeGeometry( asset, 1 ).positions.size(), 3u );
	EXPECT_TRUE( IsClose( GetModelPosition( asset, 1, 0 ), Vec3( 10.0f, 0.0f, 3.0f ), 1e-5f ) );
	EXPECT_EQ( GetBuiltMeshNames( asset ), GetNodeNames( asset ) );

	EXPECT_FALSE( ModelOperations::SplitSubMesh( asset, 1, 0 ) );
}

TEST( ModelOperationsTests, SplittingKeepsChildrenOnTheirParents )
{
	ModelAsset asset      = MakeThreeNodes();
	asset.nodes[2].parent = 1;

	ASSERT_TRUE( ModelOperations::SplitSubMesh( asset, 0, 1 ) );

	EXPECT_EQ( asset.nodes[3].name, "third" );
	EXPECT_EQ( asset.nodes[3].parent, 2u );
	EXPECT_EQ( asset.nodes[2].name, "second" );
}

TEST( ModelOperationsTests, ChangingTheMaterialJoinsAnotherSubMeshUsingIt )
{
	ModelAsset asset = MakeThreeNodes();

	ASSERT_TRUE( ModelOperations::SetMaterialSlot( asset.geometries[0], 1, "stone" ) );
	EXPECT_EQ( asset.geometries[0].GetMaterialSlots(), ( std::vector<std::string>{ "stone" } ) );

	ASSERT_TRUE( ModelOperations::SetMaterialSlot( asset.geometries[2], 0, "" ) );
	EXPECT_EQ( asset.geometries[2].GetMaterialSlots(), ( std::vector<std::string>{ "" } ) );

	EXPECT_FALSE( ModelOperations::SetMaterialSlot( asset.geometries[2], 0, "" ) );
	EXPECT_FALSE( ModelOperations::SetMaterialSlot( asset.geometries[0], 4, "wood" ) );
}

TEST( ModelOperationsTests, TransformingTheModelMovesEveryNodeWhereverItIs )
{
	ModelAsset asset                  = MakeThreeNodes();
	asset.nodes[1].transform.position = Vec3( 0.0f, 5.0f, 0.0f );

	ModelOperations::Transform( asset, Transform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ).ToMatrix44() );

	EXPECT_TRUE( IsClose( GetModelPosition( asset, 0, 1 ), Vec3( 2.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetModelPosition( asset, 1, 1 ), Vec3( 42.0f, 10.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( asset.nodes[1].transform.position == Vec3( 0.0f, 5.0f, 0.0f ) );
}

namespace
{
ModelAsset MakeSkinnedNodes()
{
	ModelAsset       asset = MakeThreeNodes();
	ModelAsset::Node bone;
	bone.name   = "bone";
	bone.type   = "LimbNode";
	bone.parent = 0;
	asset.nodes.push_back( bone );

	ModelAsset::Skin skin;
	skin.geometry = 0;
	skin.sourceId = 5;
	skin.bones    = { ModelAsset::SkinBone{ 0, Matrix44(), Matrix44(), 6 }, ModelAsset::SkinBone{ 3, Matrix44(), Matrix44(), 7 } };
	asset.skins.push_back( skin );

	PolygonMesh& first = asset.geometries[0];
	first.weights.assign( first.positions.size(), { VertexWeight{ 0, 0.5f }, VertexWeight{ 1, 0.5f } } );
	first.weights[5] = { VertexWeight{ 1, 1.0f } };

	AnimationClip          clip;
	AnimationClip::Layer   layer;
	AnimationClip::Channel boneChannel;
	boneChannel.node     = 3;
	boneChannel.property = "Lcl Rotation";
	AnimationClip::Channel thirdChannel;
	thirdChannel.node     = 2;
	thirdChannel.property = "Lcl Translation";
	layer.channels        = { boneChannel, thirdChannel };
	clip.layers           = { layer };
	asset.clips           = { clip };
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

TEST( ModelOperationsTests, DeletingABoneLeavesItsSkinAndAnimation )
{
	ModelAsset asset = MakeSkinnedNodes();
	ASSERT_TRUE( ModelOperations::DeleteNode( asset, 3 ) );

	ASSERT_EQ( asset.skins[0].bones.size(), 1u );
	EXPECT_EQ( asset.skins[0].bones[0].node, 0u );
	EXPECT_EQ( asset.skins[0].bones[0].sourceId, 6 );
	ASSERT_EQ( asset.geometries[0].weights[0].size(), 1u );
	EXPECT_FLOAT_EQ( asset.geometries[0].weights[0][0].weight, 1.0f );
	EXPECT_TRUE( asset.geometries[0].weights[5].empty() );

	ASSERT_EQ( asset.clips[0].layers[0].channels.size(), 1u );
	EXPECT_EQ( asset.clips[0].layers[0].channels[0].node, 2u );
}

TEST( ModelOperationsTests, DeletingASkinnedNodeTakesItsSkin )
{
	ModelAsset asset = MakeSkinnedNodes();
	ASSERT_TRUE( ModelOperations::DeleteNode( asset, 1 ) );
	EXPECT_EQ( asset.skins[0].geometry, 0u );
	EXPECT_EQ( asset.skins[0].bones[1].node, 2u );
	EXPECT_EQ( asset.clips[0].layers[0].channels[1].node, 1u );

	ASSERT_TRUE( ModelOperations::DeleteNode( asset, 0 ) );
	EXPECT_TRUE( asset.skins.empty() );
}

TEST( ModelOperationsTests, SplittingASkinnedNodeSkinsBothParts )
{
	ModelAsset asset        = MakeSkinnedNodes();
	asset.nodes[0].sourceId = 10;
	ASSERT_TRUE( ModelOperations::SplitSubMesh( asset, 0, 1 ) );

	const ModelAsset::Node& split = asset.nodes[1];
	EXPECT_EQ( split.sourceId, 0 );
	EXPECT_EQ( split.sourceGeometryId, 0 );
	ASSERT_EQ( asset.skins.size(), 2u );
	const ModelAsset::Skin* splitSkin = asset.FindSkin( split.geometry );
	ASSERT_NE( splitSkin, nullptr );
	EXPECT_EQ( splitSkin->sourceId, 0 );
	EXPECT_EQ( splitSkin->bones[1].node, 4u );
	EXPECT_EQ( splitSkin->bones[1].sourceId, 0 );
	EXPECT_EQ( asset.skins[0].bones[1].node, 4u );

	const PolygonMesh& splitMesh = asset.geometries[split.geometry];
	ASSERT_EQ( splitMesh.weights.size(), 3u );
	EXPECT_EQ( splitMesh.weights[2].size(), 1u );
	EXPECT_EQ( asset.geometries[0].weights.size(), 3u );
	EXPECT_EQ( asset.clips[0].layers[0].channels[0].node, 4u );
	EXPECT_EQ( asset.clips[0].layers[0].channels[1].node, 3u );
}
namespace
{
ModelAsset MakeBoundNodes()
{
	ModelAsset       asset = MakeSkinnedNodes();
	ModelAsset::Node tip;
	tip.name               = "tip";
	tip.type               = "LimbNode";
	tip.parent             = 3;
	tip.transform.position = Vec3( 0.0f, 1.0f, 0.0f );
	asset.nodes.push_back( tip );
	asset.nodes[3].transform.position = Vec3( 1.0f, 2.0f, 0.0f );

	for( u32 node = 0; node < asset.nodes.size(); ++node )
	{
		asset.nodes[node].bindPose = asset.GetModelMatrix( node );
	}
	for( ModelAsset::SkinBone& bone : asset.skins[0].bones )
	{
		bone.boneBindMatrix = *asset.nodes[bone.node].bindPose;
		bone.meshBindMatrix = bone.boneBindMatrix.Inverse() * asset.GetModelMatrix( 0 );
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
} // namespace

TEST( ModelOperationsTests, MovingAGroupMovesItsChildrenAlong )
{
	ModelAsset asset  = MakeThreeNodes();
	asset.fileToModel = Transform( Vec3::V_Zero, Quat(), Vec3( 0.5f, 0.5f, 0.5f ) ).ToMatrix44();
	ModelAsset::Node group;
	group.name = "group";
	asset.nodes.push_back( group );
	asset.nodes[2].parent             = 3;
	asset.nodes[2].transform.position = Vec3( 0.0f, 1.0f, 0.0f );

	ASSERT_TRUE( ModelOperations::SetNodeModelMatrix( asset, 3, asset.fileToModel * MakeTranslation( Vec3( 5.0f, 3.0f, 0.0f ) ) ) );
	EXPECT_TRUE( IsClose( asset.nodes[3].transform.position, Vec3( 5.0f, 3.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Vec3( asset.GetModelMatrix( 2 ).col[3] ), Vec3( 2.5f, 2.0f, 0.0f ), 1e-5f ) );
	EXPECT_FALSE( ModelOperations::SetNodeModelMatrix( asset, 9, Matrix44() ) );
}

TEST( ModelOperationsTests, MovingABoundBoneMovesItsBindAndKeepsTheMesh )
{
	ModelAsset asset = MakeBoundNodes();
	ModelData  before;
	asset.BuildModelData( before );
	const ModelAsset::SkinBone oldBone = asset.skins[0].bones[1];
	const Matrix44             oldMesh = asset.skins[0].bones[0].boneBindMatrix;
	const Matrix44             oldTip  = *asset.nodes[4].bindPose;
	const Matrix44             target  = MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ) * asset.GetModelMatrix( 3 );

	ASSERT_TRUE( ModelOperations::SetNodeModelMatrix( asset, 3, target ) );
	EXPECT_TRUE( IsCloseMatrix( *asset.nodes[3].bindPose, target ) );
	EXPECT_TRUE( IsCloseMatrix( *asset.nodes[4].bindPose, MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ) * oldTip ) );
	EXPECT_TRUE( IsCloseMatrix( asset.skins[0].bones[0].boneBindMatrix, oldMesh ) );

	const ModelAsset::SkinBone& bone = asset.skins[0].bones[1];
	EXPECT_TRUE( IsCloseMatrix( bone.boneBindMatrix, target ) );
	EXPECT_TRUE( IsCloseMatrix( bone.boneBindMatrix * bone.meshBindMatrix, oldBone.boneBindMatrix * oldBone.meshBindMatrix ) );

	// Note: Its rest matched its bind, so it still does
	EXPECT_TRUE( IsCloseMatrix( asset.GetModelMatrix( 3 ), target ) );
	ModelData after;
	asset.BuildModelData( after );
	Skeleton     skeleton;
	SkeletonPose pose;
	after.animationLib.Sample( nullptr, 0.0, after.skeletonData, skeleton );
	skeleton.Pose( after.skeletonData );
	pose = BuildTestPose( skeleton, after.palette );
	ASSERT_EQ( after.positions.size(), before.positions.size() );
	for( u64 vertex = 0; vertex < after.positions.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( after.positions[vertex], before.positions[vertex], 1e-5f ) ) << vertex;
		Vec3 posed = Vec3::V_Zero;
		for( int i = 0; i < 4; ++i )
		{
			const float weight = ( &after.boneWeights[vertex].x )[i];
			posed += Vec3( pose.matrices[after.boneIndices[vertex][i]] * Vec4( after.positions[vertex], 1.0f ) ) * Scalar( weight );
		}
		EXPECT_TRUE( IsClose( posed, after.positions[vertex], 1e-4f ) ) << vertex;
	}
}

TEST( ModelOperationsTests, MovingABoneBoundElsewhereKeepsItsRest )
{
	// Note: The bone's rest is an animation's first frame, away from where it was bound
	ModelAsset asset        = MakeBoundNodes();
	asset.nodes[3].bindPose = MakeTranslation( Vec3( 0.0f, 9.0f, 0.0f ) );
	const Transform rest    = asset.nodes[3].transform;

	ASSERT_TRUE( ModelOperations::SetNodeModelMatrix( asset, 3, MakeTranslation( Vec3( 0.0f, 10.0f, 0.0f ) ) ) );
	EXPECT_TRUE( asset.nodes[3].transform.position == rest.position );
	EXPECT_TRUE( IsCloseMatrix( *asset.nodes[3].bindPose, MakeTranslation( Vec3( 0.0f, 10.0f, 0.0f ) ) ) );
}

TEST( ModelOperationsTests, DeletingANodeKeepsItsChildrensFbxPartsInStep )
{
	ModelAsset       asset = MakeThreeNodes();
	ModelAsset::Node group;
	group.name               = "group";
	group.transform.position = Vec3( 5.0f, 0.0f, 0.0f );
	asset.nodes.push_back( group );
	asset.nodes[2].parent         = 3;
	asset.nodes[2].transformParts = TransformParts();

	ASSERT_TRUE( ModelOperations::DeleteNode( asset, 3 ) );
	ASSERT_TRUE( asset.nodes[2].transformParts.has_value() );
	EXPECT_TRUE( IsClose( asset.nodes[2].transformParts->translation, Vec3( 5.0f, 0.0f, 0.0f ), 1e-5f ) );
}
TEST( ModelOperationsTests, AddedBonesAreNamedLikeBlenderAndSitInTheirParent )
{
	ModelAsset asset = MakeBoundNodes();
	const u32  root  = ModelOperations::AddBone( asset, ModelAsset::Node::kNoIndex, MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) ) );
	const u32  child = ModelOperations::AddBone( asset, root, MakeTranslation( Vec3( 1.0f, 2.0f, 0.0f ) ) );
	ASSERT_EQ( child, root + 1 );
	EXPECT_EQ( asset.nodes[root].name, "Bone" );
	EXPECT_EQ( asset.nodes[child].name, "Bone.001" );
	EXPECT_TRUE( asset.nodes[child].IsBone() );
	EXPECT_EQ( asset.nodes[child].parent, root );
	EXPECT_TRUE( IsClose( asset.nodes[child].transform.position, Vec3( 0.0f, 2.0f, 0.0f ), 1e-5f ) );
	ASSERT_TRUE( asset.nodes[child].transformParts.has_value() );
	EXPECT_TRUE( IsClose( asset.nodes[child].transformParts->translation, Vec3( 0.0f, 2.0f, 0.0f ), 1e-5f ) );

	ASSERT_TRUE( asset.nodes[child].bindPose.has_value() );
	EXPECT_TRUE( IsCloseMatrix( *asset.nodes[child].bindPose, MakeTranslation( Vec3( 1.0f, 2.0f, 0.0f ) ) ) );
	EXPECT_EQ( ModelOperations::AddBone( asset, 99, Matrix44() ), ModelAsset::Node::kNoIndex );
}

TEST( ModelOperationsTests, ABoneAddedToAModelWithoutABindPoseHasNone )
{
	ModelAsset asset = MakeThreeNodes();
	const u32  bone  = ModelOperations::AddBone( asset, 0, MakeTranslation( Vec3( 3.0f, 0.0f, 0.0f ) ) );
	EXPECT_FALSE( asset.nodes[bone].bindPose.has_value() );
	EXPECT_TRUE( IsCloseMatrix( asset.GetModelMatrix( bone ), MakeTranslation( Vec3( 3.0f, 0.0f, 0.0f ) ) ) );
}

TEST( ModelOperationsTests, SettingAWeightScalesTheOtherBonesToMakeUpTheRest )
{
	ModelAsset asset = MakeBoundNodes();
	ASSERT_TRUE( ModelOperations::SetBoneWeight( asset, 0, { 0, 1 }, 3, 0.8f ) );
	const std::vector<VertexWeight>& weights = asset.geometries[0].weights[0];
	ASSERT_EQ( weights.size(), 2u );
	EXPECT_FLOAT_EQ( weights[0].weight, 0.2f );
	EXPECT_EQ( weights[1].bone, 1u );
	EXPECT_FLOAT_EQ( weights[1].weight, 0.8f );
	EXPECT_FALSE( ModelOperations::SetBoneWeight( asset, 0, { 0, 1 }, 3, 0.8f ) );

	ASSERT_TRUE( ModelOperations::SetBoneWeight( asset, 0, { 0 }, 3, 0.0f ) );
	ASSERT_EQ( asset.geometries[0].weights[0].size(), 1u );
	EXPECT_FLOAT_EQ( asset.geometries[0].weights[0][0].weight, 1.0f );
	EXPECT_FALSE( ModelOperations::SetBoneWeight( asset, 0, { 0 }, 9, 1.0f ) );
}

TEST( ModelOperationsTests, AssigningANewBoneAddsItToTheSkinBoundWhereItIs )
{
	ModelAsset                 asset    = MakeBoundNodes();
	const ModelAsset::SkinBone existing = asset.skins[0].bones[0];
	ASSERT_TRUE( ModelOperations::SetBoneWeight( asset, 0, { 5 }, 4, 1.0f ) );
	ASSERT_EQ( asset.skins[0].bones.size(), 3u );
	const ModelAsset::SkinBone& tip = asset.skins[0].bones[2];
	EXPECT_EQ( tip.node, 4u );
	EXPECT_TRUE( IsCloseMatrix( tip.boneBindMatrix, *asset.nodes[4].bindPose ) );
	EXPECT_TRUE( IsCloseMatrix( tip.boneBindMatrix * tip.meshBindMatrix, existing.boneBindMatrix * existing.meshBindMatrix ) );
	ASSERT_EQ( asset.geometries[0].weights[5].size(), 1u );
	EXPECT_EQ( asset.geometries[0].weights[5][0].bone, 2u );

	EXPECT_FALSE( ModelOperations::SetBoneWeight( asset, 0, { 5 }, 2, 0.0f ) );
	EXPECT_EQ( asset.skins[0].bones.size(), 3u );
}

// Note: Any of these inverting a squashed matrix would fail the test with an assert
TEST( ModelOperationsTests, SquashedNodesAreRefusedRatherThanInverted )
{
	const Matrix44 flat = Transform( Vec3::V_Zero, Quat(), Vec3( 1.0f, 0.0f, 1.0f ) ).ToMatrix44();

	ModelAsset asset = MakeBoundNodes();
	EXPECT_FALSE( ModelOperations::SetNodeModelMatrix( asset, 3, flat ) );

	// Note: The tip's parent, then the tip itself, squashed where they are and where they were bound
	asset.nodes[3].transform.scale = Vec3( 1.0f, 0.0f, 1.0f );
	asset.nodes[3].bindPose        = asset.GetModelMatrix( 3 );
	EXPECT_FALSE( ModelOperations::SetNodeModelMatrix( asset, 4, MakeTranslation( Vec3( 0.0f, 5.0f, 0.0f ) ) ) );
	EXPECT_EQ( ModelOperations::AddBone( asset, 3, MakeTranslation( Vec3( 0.0f, 5.0f, 0.0f ) ) ), ModelAsset::Node::kNoIndex );

	asset.nodes[4].bindPose = flat;
	EXPECT_FALSE( ModelOperations::SetBoneWeight( asset, 0, { 5 }, 4, 1.0f ) );
	EXPECT_EQ( asset.skins[0].bones.size(), 2u );

	ModelData data;
	asset.BuildModelData( data );
	EXPECT_FALSE( data.skeletonData.IsEmpty() );
}

TEST( ModelOperationsTests, TransformingLeavesASquashedNodeAsItIs )
{
	ModelAsset asset               = MakeThreeNodes();
	asset.nodes[1].transform.scale = Vec3( 1.0f, 0.0f, 1.0f );
	const PolygonMesh squashed     = GetNodeGeometry( asset, 1 );

	ModelOperations::Transform( asset, MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) ) );
	EXPECT_TRUE( GetNodeGeometry( asset, 1 ).positions == squashed.positions );
	EXPECT_FALSE( GetNodeGeometry( asset, 0 ).positions == MakeThreeNodes().geometries[0].positions );
}

TEST( ModelOperationsTests, AssigningABoneToAnUnskinnedMeshGivesItASkin )
{
	ModelAsset asset = MakeBoundNodes();
	ASSERT_TRUE( ModelOperations::SetBoneWeight( asset, 1, { 0 }, 3, 1.0f ) );
	const ModelAsset::Skin* skin = asset.FindSkin( asset.nodes[1].geometry );
	ASSERT_NE( skin, nullptr );
	ASSERT_EQ( skin->bones.size(), 1u );
	EXPECT_TRUE( IsCloseMatrix( skin->bones[0].boneBindMatrix * skin->bones[0].meshBindMatrix, asset.GetModelMatrix( 1 ) ) );
	EXPECT_EQ( asset.geometries[asset.nodes[1].geometry].weights.size(), asset.geometries[asset.nodes[1].geometry].positions.size() );

	ModelData data;
	asset.BuildModelData( data );
	Skeleton     skeleton;
	SkeletonPose pose;
	data.animationLib.Sample( nullptr, 0.0, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	pose = BuildTestPose( skeleton, data.palette );
	for( const Matrix44& matrix : pose.matrices )
	{
		EXPECT_TRUE( IsCloseMatrix( matrix, Matrix44() ) );
	}
}

TEST( ModelOperationsTests, NormalizingMakesWeightsAddUpToOne )
{
	ModelAsset asset               = MakeBoundNodes();
	asset.geometries[0].weights[0] = { VertexWeight{ 0, 0.2f }, VertexWeight{ 1, 0.2f }, VertexWeight{ 1, 0.0f } };
	ASSERT_TRUE( ModelOperations::NormalizeWeights( asset, 0, { 0, 1 } ) );
	ASSERT_EQ( asset.geometries[0].weights[0].size(), 2u );
	EXPECT_FLOAT_EQ( asset.geometries[0].weights[0][0].weight, 0.5f );
	EXPECT_FALSE( ModelOperations::NormalizeWeights( asset, 0, { 0, 1 } ) );
}
namespace
{
constexpr i64 kSecond = AnimationClip::kTicksPerSecond;

ModelAsset MakeClipNodes()
{
	ModelAsset    asset = MakeThreeNodes();
	AnimationClip clip;
	clip.name = "wave";
	clip.stop = kSecond;
	clip.layers.push_back( AnimationClip::Layer{ "BaseLayer" } );
	asset.clips.push_back( clip );
	return asset;
}

Vec3 GetPosedPosition( const ModelAsset& asset, u32 node, double seconds )
{
	ModelData data;
	asset.BuildModelData( data );
	Skeleton skeleton;
	data.animationLib.Sample( &data.animationLib.clips[0], seconds, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	return Vec3( skeleton.GetObjectMatrix( node ).col[3] );
}
} // namespace

TEST( ModelOperationsTests, AutoKeyKeysOnlyWhatChangedAndKeepsTheStart )
{
	ModelAsset asset = MakeClipNodes();
	const Vec3 rest  = asset.nodes[1].transform.position;
	Transform  local = asset.nodes[1].transform;
	local.position   = rest + Vec3( 0.0f, 3.0f, 0.0f );
	ASSERT_TRUE( ModelOperations::KeyNodeTransform( asset, 0, 1, kSecond / 2, local ) );

	const std::vector<AnimationClip::Channel>& channels = asset.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].property, "Lcl Translation" );
	ASSERT_TRUE( channels[0].curves[1].has_value() );
	ASSERT_EQ( channels[0].curves[1]->keys.size(), 2u );
	EXPECT_EQ( channels[0].curves[1]->keys[0].time, 0 );
	EXPECT_EQ( channels[0].curves[1]->keys[1].time, kSecond / 2 );

	EXPECT_TRUE( IsClose( GetPosedPosition( asset, 1, 0.0 ), Vec3( asset.GetModelMatrix( 1 ).col[3] ), 1e-4f ) );
	EXPECT_TRUE( IsClose( GetPosedPosition( asset, 1, 0.5 ), Vec3( asset.GetModelMatrix( 1 ).col[3] ) + Vec3( 0.0f, 3.0f, 0.0f ), 1e-4f ) );

	local.position = rest + Vec3( 0.0f, 4.0f, 0.0f );
	ASSERT_TRUE( ModelOperations::KeyNodeTransform( asset, 0, 1, kSecond / 2, local ) );
	EXPECT_EQ( asset.clips[0].layers[0].channels[0].curves[1]->keys.size(), 2u );
	EXPECT_FALSE( ModelOperations::KeyNodeTransform( asset, 0, 1, kSecond / 2, local ) );
	EXPECT_FALSE( ModelOperations::KeyNodeTransform( asset, 3, 1, 0, local ) );
}

TEST( ModelOperationsTests, SetKeyKeysEverythingAsItIs )
{
	ModelAsset asset = MakeClipNodes();
	ASSERT_TRUE( ModelOperations::KeyNodeTransform( asset, 0, 2, kSecond, asset.nodes[2].transform, true ) );
	EXPECT_EQ( asset.clips[0].layers[0].channels.size(), 3u );
	EXPECT_EQ( ModelOperations::GetKeyTimes( asset.clips[0], 2 ), ( std::vector<i64>{ 0, kSecond } ) );
	EXPECT_TRUE( ModelOperations::GetKeyTimes( asset.clips[0], 1 ).empty() );
}

TEST( ModelOperationsTests, KeyedRotationsTakeTheNearestTurn )
{
	// Note: Keyed to -5, stored as 355 so it turns 5
	ModelAsset asset = MakeClipNodes();
	Transform  local = asset.nodes[1].transform;
	local.rotation   = QuatFromEuler( Vec3( 0.0f, 350.0f, 0.0f ) );
	ASSERT_TRUE( ModelOperations::KeyNodeTransform( asset, 0, 1, 0, local ) );
	local.rotation = QuatFromEuler( Vec3( 0.0f, -5.0f, 0.0f ) );
	ASSERT_TRUE( ModelOperations::KeyNodeTransform( asset, 0, 1, kSecond, local ) );

	const AnimationClip::Channel& rotation = asset.clips[0].layers[0].channels[0];
	ASSERT_EQ( rotation.property, "Lcl Rotation" );
	const AnimationClip::Curve& yCurve = *rotation.curves[1];
	ASSERT_EQ( yCurve.keys.size(), 2u );
	EXPECT_NEAR( yCurve.keys[1].value - yCurve.keys[0].value, 5.0f, 1e-2f );
}

TEST( ModelOperationsTests, KeysCanBeDeletedAndMoved )
{
	ModelAsset asset = MakeClipNodes();
	ASSERT_TRUE( ModelOperations::KeyNodeTransform( asset, 0, 1, kSecond / 2, asset.nodes[1].transform, true ) );
	ASSERT_TRUE( ModelOperations::KeyNodeTransform( asset, 0, 2, kSecond / 2, asset.nodes[2].transform, true ) );

	ASSERT_TRUE( ModelOperations::MoveKeys( asset, 0, 1, kSecond / 2, kSecond / 4 ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( asset.clips[0], 1 ), ( std::vector<i64>{ 0, kSecond / 4 } ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( asset.clips[0], 2 ), ( std::vector<i64>{ 0, kSecond / 2 } ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( asset.clips[0], ModelAsset::Node::kNoIndex ), ( std::vector<i64>{ 0, kSecond / 4, kSecond / 2 } ) );

	ASSERT_TRUE( ModelOperations::MoveKeys( asset, 0, 1, kSecond / 4, 0 ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( asset.clips[0], 1 ), ( std::vector<i64>{ 0 } ) );
	EXPECT_FALSE( ModelOperations::MoveKeys( asset, 0, 1, kSecond / 4, 0 ) );

	ASSERT_TRUE( ModelOperations::DeleteKeys( asset, 0, ModelAsset::Node::kNoIndex, 0 ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( asset.clips[0], ModelAsset::Node::kNoIndex ), ( std::vector<i64>{ kSecond / 2 } ) );
	EXPECT_FALSE( ModelOperations::DeleteKeys( asset, 0, ModelAsset::Node::kNoIndex, 0 ) );
}
