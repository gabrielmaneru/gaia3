#include "modelOperations.h"
#include "polygonPrimitives.h"
#include "testAsserts.h"
#include "testSkinning.h"

#include <core/animation/clipSampling.h>
#include <core/math/conversions.h>
#include <core/math/geometry/polygon.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/scaledTransform.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/modelDrawData.h>
#include <core/model/polygonMesh.h>
#include <core/model/skeleton.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <map>
#include <set>
#include <string>
#include <utility>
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

u64 GetTriangleCount( const ModelSource& source )
{
	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	return data.GetTriangleCount();
}

PolygonMesh MakeCube()
{
	// Note: One normal for each face, in the order of BoxTopology
	PolygonMesh mesh;
	mesh.positions.resize( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( Vec3( -1.0f, -1.0f, -1.0f ), Vec3( 1.0f, 1.0f, 1.0f ), mesh.positions.data() );
	mesh.normals = { Vec3( 0.0f, 0.0f, -1.0f ), Vec3( 0.0f, 0.0f, 1.0f ), Vec3( -1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, -1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	for( u32 face = 0; face < BoxTopology::kFaceCount; ++face )
	{
		const u32( &quad )[4] = BoxTopology::kQuads[face];
		AddPolygon( mesh, { quad[0], quad[1], quad[2], quad[3] }, "", face );
	}
	return mesh;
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

// Note: Every index is in range, and every normal has length 1
void ExpectValidIndices( const PolygonMesh& mesh )
{
	for( const PolygonVertex& vertex : mesh.vertices )
	{
		ASSERT_LT( vertex.position, mesh.positions.size() );
		if( !mesh.uvs.empty() )
		{
			ASSERT_LT( vertex.uv, mesh.uvs.size() );
		}
		ASSERT_LT( vertex.normal, mesh.normals.size() );
		EXPECT_NEAR( mesh.normals[vertex.normal].LengthSq(), 1.0f, 1e-5f );
	}
	EXPECT_TRUE( mesh.weights.empty() || mesh.weights.size() == mesh.positions.size() );
}

std::vector<u32> GetQuadPositions( u32 face )
{
	const u32( &quad )[4] = BoxTopology::kQuads[face];
	return { quad[0], quad[1], quad[2], quad[3] };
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

// Note: Each mesh is on its own bone, with the same index
ModelSource MakeThreeMeshes()
{
	PolygonMesh first = MakeTriangleGeometry( 0.0f, "stone" );
	first.positions.insert( first.positions.end(), { Vec3( 10.0f, 0.0f, 0.0f ), Vec3( 11.0f, 0.0f, 0.0f ), Vec3( 10.0f, 1.0f, 0.0f ) } );
	AddPolygon( first, { 3, 4, 5 }, "wood" );

	ModelSource source;
	source.AddMesh( "first", first );
	source.AddMesh( "second", MakeTriangleGeometry( 20.0f, "stone" ) );
	source.AddMesh( "third", MakeTriangleGeometry( 30.0f, "metal" ) );
	return source;
}

std::vector<std::string> GetBoneNames( const ModelSource& source )
{
	std::vector<std::string> names;
	for( const BoneData& bone : source.skeleton.bones )
	{
		names.push_back( bone.name );
	}
	return names;
}

std::vector<std::string> GetMeshNames( const ModelSource& source )
{
	std::vector<std::string> names;
	for( const ModelSource::Mesh& mesh : source.meshes )
	{
		names.push_back( mesh.name );
	}
	return names;
}

Vec3 GetModelPosition( const ModelSource& source, u32 meshIndex, u32 position )
{
	return Vec3( source.GetMeshMatrix( meshIndex ) * Vec4( source.meshes[meshIndex].geometry.positions[position], 1.0f ) );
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
	return Normalize( Cross( b - a, c - a ) );
}

std::vector<std::string> GetBuiltMeshNames( const ModelSource& source )
{
	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );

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

	ModelOperations::Transform( mesh, GetMatrix44FromScaledTransform( ScaledTransform( Vec3( 5.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ) ) );

	EXPECT_TRUE( IsClose( mesh.positions[0], Vec3( 3.0f, -2.0f, -2.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.positions[6], Vec3( 7.0f, 2.0f, 2.0f ), 1e-5f ) );

	EXPECT_TRUE( IsClose( mesh.normals[5], Vec3::V_Up, 1e-5f ) );
}

TEST( ModelOperationsTests, CentimetersToMetersAndBackKeepsTheModel )
{
	PolygonMesh mesh = MakeCube();
	ModelOperations::Transform( mesh, GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 100.0f, 100.0f, 100.0f ) ) ) );
	EXPECT_TRUE( IsClose( mesh.positions[6], Vec3( 100.0f, 100.0f, 100.0f ), 1e-3f ) );

	ModelOperations::Transform( mesh, GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 0.01f, 0.01f, 0.01f ) ) ) );
	EXPECT_TRUE( IsClose( mesh.positions[0], Vec3( -1.0f, -1.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.positions[6], Vec3( 1.0f, 1.0f, 1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.normals[5], Vec3::V_Up, 1e-5f ) );
}

TEST( ModelOperationsTests, UnevenScaleKeepsNormalsAtRightAnglesToTheSurface )
{
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, -1.0f ), Vec3( -1.0f, 1.0f, 0.0f ) };
	mesh.normals   = { Normalize( Vec3( 1.0f, 1.0f, 0.0f ) ) };
	AddPolygon( mesh, { 0, 1, 2 }, "", 0 );

	ModelOperations::Transform( mesh, GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 1.0f, 1.0f ) ) ) );

	EXPECT_TRUE( IsClose( mesh.normals[0], GetWindingNormal( mesh, 0 ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mesh.normals[0], Normalize( Vec3( 0.5f, 1.0f, 0.0f ) ), 1e-5f ) );
}

TEST( ModelOperationsTests, MirroringKeepsFacesFacingOut )
{
	PolygonMesh mesh = MakeCube();

	ModelOperations::Transform( mesh, GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, Quat(), Vec3( -1.0f, 1.0f, 1.0f ) ) ) );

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
	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 5, 0 ), Vec3::V_Down, 1e-5f ) );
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

	// Note: The faces of a cube meet at 90 degrees, so each vertex has the normal of its face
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
			EXPECT_TRUE( IsClose( GetVertexNormal( mesh, polygon, vertex ), Normalize( GetVertexPosition( mesh, polygon, vertex ) ), 1e-5f ) );
		}
	}
}

TEST( ModelOperationsTests, AutoSmoothRoundsACylinderAndKeepsItsCapsFlat )
{
	PolygonMesh mesh = MakeHexagonalPrism();

	// Note: The sides of the prism meet at 60 degrees, and the caps at 90
	ModelOperations::AutoSmooth( mesh, 70.0f );

	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 0, 0 ), Vec3::V_Up, 1e-5f ) );
	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 1, 0 ), Vec3::V_Down, 1e-5f ) );

	const Vec3& sideNormal = GetVertexNormal( mesh, 2, 0 );
	EXPECT_TRUE( IsClose( sideNormal, Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_EQ( mesh.vertices[mesh.polygons[2].firstVertex].normal, mesh.vertices[mesh.polygons[7].firstVertex + 1].normal );
}

TEST( ModelOperationsTests, AutoSmoothOnlyChangesTheGivenPolygons )
{
	PolygonMesh mesh = MakeCube();

	ModelOperations::AutoSmooth( mesh, 180.0f, { 5 } );

	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 5, 0 ), Normalize( GetVertexPosition( mesh, 5, 0 ) ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 2, 0 ), Vec3( -1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( ModelOperationsTests, SmoothingSomeFacesMatchesSmoothingAll )
{
	// Note: Smoothing only a few faces also uses their neighbors, so they get the same normals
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
	EXPECT_EQ( ModelOperations::GetEdges( mesh ).size(), 12u );

	ModelDrawData data;
	mesh.BuildDrawData( data );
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
			area += Cross( b - origin, c - origin ).Length() * 0.5f;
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
	// Note: Joined, the faces would make an L, which can't be drawn as a fan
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
	// Note: A flat ring, like a roof around a courtyard, which can't be a single polygon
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
	// Note: The UVs are mirrored at the middle. Joined, one texture would stretch over both faces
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
	// Note: The normals at the side in the middle are tilted, like in a wall that is smoothed with the walls around it
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, -1.0f ), Vec3( 1.0f, 0.0f, -1.0f ), Vec3( 2.0f, 0.0f, -1.0f ) };
	mesh.normals   = { Vec3::V_Up, Normalize( Vec3( 0.3f, 1.0f, 0.0f ) ) };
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
	ModelSource source;
	source.AddMesh( "left", left );
	source.AddMesh( "right", right );

	EXPECT_EQ( ModelOperations::MergeFlatFaces( source, 1.0f, 30.0f ), 2u );
	EXPECT_EQ( source.meshes[0].geometry.polygons.size(), 1u );
	EXPECT_EQ( source.meshes[1].geometry.polygons.size(), 1u );
	EXPECT_EQ( source.meshes[1].geometry.polygons[0].vertexCount, 4u );
}
TEST( ModelOperationsTests, MergingFlatFacesDoesNotCreepAlongAGentleCurve )
{
	// Note: Each face bends half a degree from the last one. So it is within one degree of its neighbors, but not of the first face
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
	PolygonMesh   mesh = MakeCube();
	ModelDrawData before;
	mesh.BuildDrawData( before );

	std::vector<u32> firstTriangles;
	EXPECT_EQ( ModelOperations::Triangulate( mesh, {}, &firstTriangles ), 6u );

	ASSERT_EQ( mesh.polygons.size(), 12u );
	EXPECT_EQ( firstTriangles, ( std::vector<u32>{ 0, 2, 4, 6, 8, 10 } ) );
	for( const Polygon& polygon : mesh.polygons )
	{
		EXPECT_EQ( polygon.vertexCount, 3u );
	}
	EXPECT_EQ( mesh.positions.size(), 8u );

	ModelDrawData after;
	mesh.BuildDrawData( after );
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
	ModelSource source = MakeThreeMeshes();

	EXPECT_EQ( ModelOperations::Triangulate( source ), 0u );
	EXPECT_EQ( GetTriangleCount( source ), 4u );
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
	// Note: The shared side is written twice, as some exporters do
	PolygonMesh mesh;
	mesh.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 2.0f, 1.0f, 0.0f ), Vec3( 1.0f, 1.00001f, 0.0f ) };
	AddPolygon( mesh, { 0, 1, 2, 3 } );
	AddPolygon( mesh, { 4, 5, 6, 7 } );
	ASSERT_EQ( ModelOperations::GetEdges( mesh ).size(), 8u );

	EXPECT_EQ( ModelOperations::MergeByDistance( mesh, 0.001f, 30.0f ), 2u );

	EXPECT_EQ( mesh.positions.size(), 6u );
	EXPECT_EQ( mesh.polygons.size(), 2u );
	EXPECT_EQ( ModelOperations::GetEdges( mesh ).size(), 7u );

	EXPECT_TRUE( IsClose( GetVertexNormal( mesh, 1, 0 ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( ModelOperationsTests, MergeByDistanceDropsFacesThatCollapse )
{
	ModelSource  source = MakeThreeMeshes();
	PolygonMesh& third  = source.meshes[2].geometry;
	third.positions[2]  = third.positions[1];

	EXPECT_EQ( ModelOperations::MergeByDistance( source, 0.001f, 30.0f ), 1u );

	// Note: The only face of the third mesh is now a line
	EXPECT_EQ( GetTriangleCount( source ), 3u );
	EXPECT_TRUE( third.polygons.empty() );
	EXPECT_TRUE( third.positions.empty() );
	EXPECT_EQ( GetMeshNames( source ), ( std::vector<std::string>{ "first", "second", "third" } ) );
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
	const ModelSource source = MakeThreeMeshes();

	EXPECT_EQ( source.meshes[0].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "stone", "wood" } ) );
	EXPECT_EQ( source.meshes[2].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "metal" } ) );
}

TEST( ModelOperationsTests, RenamingABoneRenamesTheMeshItCarries )
{
	ModelSource source = MakeThreeMeshes();

	EXPECT_TRUE( ModelOperations::RenameBone( source, 1, "middle" ) );
	EXPECT_EQ( GetBoneNames( source ), ( std::vector<std::string>{ "first", "middle", "third" } ) );
	EXPECT_EQ( GetMeshNames( source ), ( std::vector<std::string>{ "first", "middle", "third" } ) );

	EXPECT_FALSE( ModelOperations::RenameBone( source, 1, "middle" ) );
	EXPECT_FALSE( ModelOperations::RenameBone( source, 5, "missing" ) );
}

TEST( ModelOperationsTests, DeletingABoneDropsTheMeshItCarries )
{
	ModelSource source = MakeThreeMeshes();

	ASSERT_TRUE( ModelOperations::DeleteBone( source, 0 ) );

	EXPECT_EQ( GetBoneNames( source ), ( std::vector<std::string>{ "second", "third" } ) );
	EXPECT_EQ( source.bones.size(), 2u );
	ASSERT_EQ( source.meshes.size(), 2u );
	EXPECT_EQ( source.meshes[0].bone, 0u );
	EXPECT_EQ( source.meshes[1].bone, 1u );
	EXPECT_EQ( GetTriangleCount( source ), 2u );
	EXPECT_TRUE( source.meshes[0].geometry.positions[0] == Vec3( 20.0f, 0.0f, 0.0f ) );

	EXPECT_EQ( GetBuiltMeshNames( source ), GetMeshNames( source ) );
	EXPECT_FALSE( ModelOperations::DeleteBone( source, 5 ) );
}

TEST( ModelOperationsTests, DeletingABoneKeepsItsChildrenInPlace )
{
	ModelSource source                                 = MakeThreeMeshes();
	const u32   group                                  = source.AddBone( "group", ModelSource::kNoIndex, ScaledTransform( Vec3( 5.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) );
	source.skeleton.bones[2].parent                    = group;
	source.skeleton.bones[2].defaultTransform.position = Vec3( 0.0f, 1.0f, 0.0f );
	const Vec3 before                                  = GetModelPosition( source, 2, 0 );
	ASSERT_TRUE( IsClose( before, Vec3( 35.0f, 1.0f, 0.0f ), 1e-5f ) );

	ASSERT_TRUE( ModelOperations::DeleteBone( source, group ) );

	EXPECT_EQ( source.skeleton.bones[2].parent, SkeletonData::kNoParent );
	EXPECT_TRUE( IsClose( GetModelPosition( source, 2, 0 ), before, 1e-5f ) );
}

TEST( ModelOperationsTests, SplittingMovesASubMeshOntoABoneBesideItsMeshes )
{
	ModelSource source                                 = MakeThreeMeshes();
	source.skeleton.bones[0].defaultTransform.position = Vec3( 0.0f, 0.0f, 3.0f );

	const u32 added = ModelOperations::SplitSubMesh( source, 0, 1 );
	ASSERT_EQ( added, 3u );

	EXPECT_EQ( GetBoneNames( source ), ( std::vector<std::string>{ "first", "second", "third", "first_wood" } ) );
	ASSERT_EQ( source.meshes.size(), 4u );
	EXPECT_EQ( source.meshes[3].name, "first_wood" );
	EXPECT_EQ( source.meshes[3].bone, added );
	EXPECT_EQ( source.meshes[3].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "wood" } ) );
	EXPECT_EQ( source.meshes[0].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "stone" } ) );

	EXPECT_EQ( source.meshes[0].geometry.positions.size(), 3u );
	EXPECT_EQ( source.meshes[3].geometry.positions.size(), 3u );
	EXPECT_TRUE( IsClose( GetModelPosition( source, 3, 0 ), Vec3( 10.0f, 0.0f, 3.0f ), 1e-5f ) );
	EXPECT_EQ( GetBuiltMeshNames( source ), GetMeshNames( source ) );

	EXPECT_EQ( ModelOperations::SplitSubMesh( source, 3, 0 ), ModelSource::kNoIndex );
	EXPECT_EQ( ModelOperations::SplitSubMesh( source, 9, 0 ), ModelSource::kNoIndex );
}

TEST( ModelOperationsTests, ASplitBoneSitsUnderTheSameParentAsItsMeshesBone )
{
	ModelSource source              = MakeThreeMeshes();
	const u32   group               = source.AddBone( "group", ModelSource::kNoIndex, ScaledTransform() );
	source.skeleton.bones[0].parent = group;
	source.bones[0].bBound          = true;

	const u32 added = ModelOperations::SplitSubMesh( source, 0, 1 );
	ASSERT_NE( added, ModelSource::kNoIndex );
	EXPECT_EQ( source.skeleton.bones[added].parent, group );
	EXPECT_TRUE( source.bones[added].bBound );
	EXPECT_EQ( source.skeleton.bones[2].name, "third" );
}

TEST( ModelOperationsTests, ChangingTheMaterialJoinsAnotherSubMeshUsingIt )
{
	ModelSource source = MakeThreeMeshes();

	ASSERT_TRUE( ModelOperations::SetMaterialSlot( source.meshes[0].geometry, 1, "stone" ) );
	EXPECT_EQ( source.meshes[0].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "stone" } ) );

	ASSERT_TRUE( ModelOperations::SetMaterialSlot( source.meshes[2].geometry, 0, "" ) );
	EXPECT_EQ( source.meshes[2].geometry.GetMaterialSlots(), ( std::vector<std::string>{ "" } ) );

	EXPECT_FALSE( ModelOperations::SetMaterialSlot( source.meshes[2].geometry, 0, "" ) );
	EXPECT_FALSE( ModelOperations::SetMaterialSlot( source.meshes[0].geometry, 4, "wood" ) );
}

TEST( ModelOperationsTests, TransformingTheModelMovesEveryMeshWhereverItsBoneIs )
{
	ModelSource source                                 = MakeThreeMeshes();
	source.skeleton.bones[1].defaultTransform.position = Vec3( 0.0f, 5.0f, 0.0f );

	ModelOperations::Transform( source, GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ) ) );

	EXPECT_TRUE( IsClose( GetModelPosition( source, 0, 1 ), Vec3( 2.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetModelPosition( source, 1, 1 ), Vec3( 42.0f, 10.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( source.skeleton.bones[1].defaultTransform.position == Vec3( 0.0f, 5.0f, 0.0f ) );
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

// Note: The first mesh is skinned to its own bone and to bone 3, a joint under it that the clip turns. The clip also moves the bone of the third
// mesh
ModelSource MakeSkinnedMeshes()
{
	ModelSource source = MakeThreeMeshes();
	const u32   bone   = source.AddBone( "bone", 0, ScaledTransform(), true );

	PolygonMesh& first    = source.meshes[0].geometry;
	source.meshes[0].skin = { { ModelSource::SkinBone{ 0 }, ModelSource::SkinBone{ bone } } };
	first.weights.assign( first.positions.size(), { VertexWeight{ 0, 0.5f }, VertexWeight{ 1, 0.5f } } );
	first.weights[5] = { VertexWeight{ 1, 1.0f } };

	AnimationClip clip;
	clip.layers               = { AnimationClip::Layer{ "BaseLayer", { MakeChannel( bone, AnimationClip::Target::Rotation ), MakeChannel( 2, AnimationClip::Target::Position ) } } };
	source.animationLib.clips = { clip };
	return source;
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
	ModelSource source = MakeSkinnedMeshes();
	ASSERT_TRUE( ModelOperations::DeleteBone( source, 3 ) );

	const ModelSource::Mesh& first = source.meshes[0];
	ASSERT_EQ( first.skin.bones.size(), 1u );
	EXPECT_EQ( first.skin.bones[0].bone, 0u );
	ASSERT_EQ( first.geometry.weights[0].size(), 1u );
	EXPECT_FLOAT_EQ( first.geometry.weights[0][0].weight, 1.0f );
	EXPECT_TRUE( first.geometry.weights[5].empty() );

	const std::vector<AnimationClip::Channel>& channels = source.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].bone, 2u );
}

TEST( ModelOperationsTests, DeletingBonesMovesTheIndicesAfterThem )
{
	ModelSource source = MakeSkinnedMeshes();
	ASSERT_TRUE( ModelOperations::DeleteBone( source, 1 ) );
	EXPECT_EQ( source.meshes[0].skin.bones[1].bone, 2u );
	EXPECT_EQ( source.skeleton.bones[2].parent, 0u );
	EXPECT_EQ( source.animationLib.clips[0].layers[0].channels[0].bone, 2u );
	EXPECT_EQ( source.animationLib.clips[0].layers[0].channels[1].bone, 1u );

	// Note: Deleting the bone also deletes the skinned mesh, and the joint under it becomes a root
	ASSERT_TRUE( ModelOperations::DeleteBone( source, 0 ) );
	EXPECT_EQ( GetMeshNames( source ), ( std::vector<std::string>{ "third" } ) );
	EXPECT_EQ( source.skeleton.bones[1].parent, SkeletonData::kNoParent );
}

TEST( ModelOperationsTests, SplittingASkinnedMeshSkinsBothPartsAndCopiesItsBonesKeys )
{
	ModelSource source = MakeSkinnedMeshes();
	source.animationLib.clips[0].layers[0].channels.push_back( MakeChannel( 0, AnimationClip::Target::Scale ) );

	const u32 added = ModelOperations::SplitSubMesh( source, 0, 1 );
	ASSERT_EQ( added, 4u );

	const ModelSource::Mesh& split = source.meshes.back();
	ASSERT_EQ( split.skin.bones.size(), 2u );
	EXPECT_EQ( split.skin.bones[1].bone, 3u );
	ASSERT_EQ( split.geometry.weights.size(), 3u );
	EXPECT_EQ( split.geometry.weights[2].size(), 1u );
	EXPECT_EQ( source.meshes[0].geometry.weights.size(), 3u );

	const std::vector<AnimationClip::Channel>& channels = source.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 4u );
	EXPECT_EQ( channels[3].bone, added );
	EXPECT_EQ( channels[3].target, AnimationClip::Target::Scale );
}

namespace
{
// Note: The joint is up at 1, 2 with a tip 1 above it. Every bone is bound where it is
ModelSource MakeBoundMeshes()
{
	ModelSource source                                 = MakeSkinnedMeshes();
	source.skeleton.bones[3].defaultTransform.position = Vec3( 1.0f, 2.0f, 0.0f );
	source.AddBone( "tip", 3, ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), Quat(), Vec3::V_One ), true );

	for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
	{
		source.bones[bone].bBound     = true;
		source.bones[bone].bindMatrix = source.GetBoneMatrix( bone );
	}
	for( ModelSource::SkinBone& bone : source.meshes[0].skin.bones )
	{
		bone.boneBindMatrix = source.bones[bone.bone].bindMatrix;
		bone.meshBindMatrix = Inverse( bone.boneBindMatrix ) * source.GetMeshMatrix( 0 );
	}
	return source;
}

std::vector<Vec3> GetRestPositions( const ModelDefinition& definition, const ModelDrawData& data )
{
	const Skeleton      skeleton = PoseTestSkeleton( nullptr, 0.0, definition.skeletonData );
	const MatrixPalette pose     = BuildTestPalette( skeleton, definition.palette );

	std::vector<Vec3> positions;
	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		Vec3 posed = Vec3::V_Zero;
		for( int i = 0; i < 4; ++i )
		{
			const float weight = data.boneWeights[vertex][i];
			posed += Vec3( pose.matrices[data.boneIndices[vertex][i]] * Vec4( data.positions[vertex], 1.0f ) ) * Scalar( weight );
		}
		positions.push_back( posed );
	}
	return positions;
}
} // namespace

TEST( ModelOperationsTests, MovingAGroupMovesItsChildrenAlong )
{
	ModelSource source                                 = MakeThreeMeshes();
	source.skeleton.rootMatrix                         = GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 0.5f, 0.5f, 0.5f ) ) );
	const u32 group                                    = source.AddBone( "group", ModelSource::kNoIndex, ScaledTransform() );
	source.skeleton.bones[2].parent                    = group;
	source.skeleton.bones[2].defaultTransform.position = Vec3( 0.0f, 1.0f, 0.0f );

	ASSERT_TRUE( ModelOperations::SetBoneModelMatrix( source, group, source.skeleton.rootMatrix * MakeTranslation( Vec3( 5.0f, 3.0f, 0.0f ) ) ) );
	EXPECT_TRUE( IsClose( source.skeleton.bones[group].defaultTransform.position, Vec3( 5.0f, 3.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Vec3( source.GetBoneMatrix( 2 ).col[3] ), Vec3( 2.5f, 2.0f, 0.0f ), 1e-5f ) );
	EXPECT_FALSE( ModelOperations::SetBoneModelMatrix( source, 9, Matrix44() ) );
}

TEST( ModelOperationsTests, MovingABoundBoneMovesItsBindAndKeepsTheMesh )
{
	ModelSource     source = MakeBoundMeshes();
	ModelDefinition beforeDefinition;
	ModelDrawData   before;
	source.Build( beforeDefinition, before );
	const ModelSource::SkinBone oldBone = source.meshes[0].skin.bones[1];
	const Matrix44              oldMesh = source.meshes[0].skin.bones[0].boneBindMatrix;
	const Matrix44              oldTip  = source.bones[4].bindMatrix;
	const Matrix44              target  = MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ) * source.GetBoneMatrix( 3 );

	ASSERT_TRUE( ModelOperations::SetBoneModelMatrix( source, 3, target ) );
	EXPECT_TRUE( IsClose( source.bones[3].bindMatrix, target, 1e-4f ) );
	EXPECT_TRUE( IsClose( source.bones[4].bindMatrix, MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ) * oldTip, 1e-4f ) );
	EXPECT_TRUE( IsClose( source.meshes[0].skin.bones[0].boneBindMatrix, oldMesh, 1e-4f ) );

	const ModelSource::SkinBone& bone = source.meshes[0].skin.bones[1];
	EXPECT_TRUE( IsClose( bone.boneBindMatrix, target, 1e-4f ) );
	EXPECT_TRUE( IsClose( bone.boneBindMatrix * bone.meshBindMatrix, oldBone.boneBindMatrix * oldBone.meshBindMatrix, 1e-4f ) );

	// Note: The rest pose was the same as the bind pose, and it still is
	EXPECT_TRUE( IsClose( source.GetBoneMatrix( 3 ), target, 1e-4f ) );
	ModelDefinition afterDefinition;
	ModelDrawData   after;
	source.Build( afterDefinition, after );
	ASSERT_EQ( after.positions.size(), before.positions.size() );
	const std::vector<Vec3> posed = GetRestPositions( afterDefinition, after );
	for( u64 vertex = 0; vertex < after.positions.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( after.positions[vertex], before.positions[vertex], 1e-5f ) ) << vertex;
		EXPECT_TRUE( IsClose( posed[vertex], after.positions[vertex], 1e-4f ) ) << vertex;
	}
}

TEST( ModelOperationsTests, MovingABoneBoundElsewhereKeepsItsRest )
{
	// Note: The rest pose is the first frame of an animation, away from where the bone was bound
	ModelSource source         = MakeBoundMeshes();
	source.bones[3].bindMatrix = MakeTranslation( Vec3( 0.0f, 9.0f, 0.0f ) );
	const ScaledTransform rest = source.skeleton.bones[3].defaultTransform;

	ASSERT_TRUE( ModelOperations::SetBoneModelMatrix( source, 3, MakeTranslation( Vec3( 0.0f, 10.0f, 0.0f ) ) ) );
	EXPECT_TRUE( source.skeleton.bones[3].defaultTransform.position == rest.position );
	EXPECT_TRUE( IsClose( source.bones[3].bindMatrix, MakeTranslation( Vec3( 0.0f, 10.0f, 0.0f ) ), 1e-4f ) );
}

TEST( ModelOperationsTests, AddedBonesAreNamedLikeBlenderAndSitInTheirParent )
{
	ModelSource source = MakeBoundMeshes();
	const u32   root   = ModelOperations::AddBone( source, ModelSource::kNoIndex, MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) ) );
	const u32   child  = ModelOperations::AddBone( source, root, MakeTranslation( Vec3( 1.0f, 2.0f, 0.0f ) ) );
	ASSERT_EQ( child, root + 1 );
	EXPECT_EQ( source.skeleton.bones[root].name, "Bone" );
	EXPECT_EQ( source.skeleton.bones[child].name, "Bone.001" );
	EXPECT_TRUE( source.bones[child].bJoint );
	EXPECT_EQ( source.skeleton.bones[child].parent, root );
	EXPECT_TRUE( IsClose( source.skeleton.bones[child].defaultTransform.position, Vec3( 0.0f, 2.0f, 0.0f ), 1e-5f ) );

	EXPECT_TRUE( source.bones[child].bBound );
	EXPECT_TRUE( IsClose( source.bones[child].bindMatrix, MakeTranslation( Vec3( 1.0f, 2.0f, 0.0f ) ), 1e-4f ) );
	EXPECT_EQ( ModelOperations::AddBone( source, 99, Matrix44() ), ModelSource::kNoIndex );
}

TEST( ModelOperationsTests, ABoneAddedToAModelWithoutBoundBonesIsntBound )
{
	ModelSource source = MakeThreeMeshes();
	const u32   bone   = ModelOperations::AddBone( source, 0, MakeTranslation( Vec3( 3.0f, 0.0f, 0.0f ) ) );
	EXPECT_FALSE( source.bones[bone].bBound );
	EXPECT_TRUE( IsClose( source.GetBoneMatrix( bone ), MakeTranslation( Vec3( 3.0f, 0.0f, 0.0f ) ), 1e-4f ) );
}

TEST( ModelOperationsTests, SettingAWeightScalesTheOtherBonesToMakeUpTheRest )
{
	ModelSource source = MakeBoundMeshes();
	ASSERT_TRUE( ModelOperations::SetBoneWeight( source, 0, { 0, 1 }, 3, 0.8f ) );
	const std::vector<VertexWeight>& weights = source.meshes[0].geometry.weights[0];
	ASSERT_EQ( weights.size(), 2u );
	EXPECT_FLOAT_EQ( weights[0].weight, 0.2f );
	EXPECT_EQ( weights[1].bone, 1u );
	EXPECT_FLOAT_EQ( weights[1].weight, 0.8f );
	EXPECT_FALSE( ModelOperations::SetBoneWeight( source, 0, { 0, 1 }, 3, 0.8f ) );

	ASSERT_TRUE( ModelOperations::SetBoneWeight( source, 0, { 0 }, 3, 0.0f ) );
	ASSERT_EQ( source.meshes[0].geometry.weights[0].size(), 1u );
	EXPECT_FLOAT_EQ( source.meshes[0].geometry.weights[0][0].weight, 1.0f );
	EXPECT_FALSE( ModelOperations::SetBoneWeight( source, 0, { 0 }, 9, 1.0f ) );
	EXPECT_FALSE( ModelOperations::SetBoneWeight( source, 7, { 0 }, 3, 1.0f ) );
}

TEST( ModelOperationsTests, AssigningANewBoneAddsItToTheSkinBoundWhereItIs )
{
	ModelSource                 source   = MakeBoundMeshes();
	const ModelSource::SkinBone existing = source.meshes[0].skin.bones[0];
	ASSERT_TRUE( ModelOperations::SetBoneWeight( source, 0, { 5 }, 4, 1.0f ) );
	ASSERT_EQ( source.meshes[0].skin.bones.size(), 3u );
	const ModelSource::SkinBone& tip = source.meshes[0].skin.bones[2];
	EXPECT_EQ( tip.bone, 4u );
	EXPECT_TRUE( IsClose( tip.boneBindMatrix, source.bones[4].bindMatrix, 1e-4f ) );
	EXPECT_TRUE( IsClose( tip.boneBindMatrix * tip.meshBindMatrix, existing.boneBindMatrix * existing.meshBindMatrix, 1e-4f ) );
	ASSERT_EQ( source.meshes[0].geometry.weights[5].size(), 1u );
	EXPECT_EQ( source.meshes[0].geometry.weights[5][0].bone, 2u );

	EXPECT_FALSE( ModelOperations::SetBoneWeight( source, 0, { 5 }, 2, 0.0f ) );
	EXPECT_EQ( source.meshes[0].skin.bones.size(), 3u );
}

// Note: Without the checks, inverting one of these matrices would assert and fail the test
TEST( ModelOperationsTests, SquashedBonesAreRefusedRatherThanInverted )
{
	const Matrix44 flat = GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 1.0f, 0.0f, 1.0f ) ) );

	ModelSource source = MakeBoundMeshes();
	EXPECT_FALSE( ModelOperations::SetBoneModelMatrix( source, 3, flat ) );

	// Note: The parent of the tip, and then the tip, get a scale of 0 both at rest and where they were bound
	source.skeleton.bones[3].defaultTransform.scale = Vec3( 1.0f, 0.0f, 1.0f );
	source.bones[3].bindMatrix                      = source.GetBoneMatrix( 3 );
	EXPECT_FALSE( ModelOperations::SetBoneModelMatrix( source, 4, MakeTranslation( Vec3( 0.0f, 5.0f, 0.0f ) ) ) );
	EXPECT_EQ( ModelOperations::AddBone( source, 3, MakeTranslation( Vec3( 0.0f, 5.0f, 0.0f ) ) ), ModelSource::kNoIndex );

	source.bones[4].bindMatrix = flat;
	EXPECT_FALSE( ModelOperations::SetBoneWeight( source, 0, { 5 }, 4, 1.0f ) );
	EXPECT_EQ( source.meshes[0].skin.bones.size(), 2u );

	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	EXPECT_FALSE( definition.skeletonData.IsEmpty() );
}

TEST( ModelOperationsTests, TransformingLeavesASquashedBoneAsItIs )
{
	ModelSource source                              = MakeThreeMeshes();
	source.skeleton.bones[1].defaultTransform.scale = Vec3( 1.0f, 0.0f, 1.0f );
	const PolygonMesh squashed                      = source.meshes[1].geometry;

	ModelOperations::Transform( source, MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) ) );
	EXPECT_TRUE( source.meshes[1].geometry.positions == squashed.positions );
	EXPECT_FALSE( source.meshes[0].geometry.positions == MakeThreeMeshes().meshes[0].geometry.positions );
}

TEST( ModelOperationsTests, AssigningABoneToAnUnskinnedMeshGivesItASkin )
{
	ModelSource source = MakeBoundMeshes();
	ASSERT_TRUE( ModelOperations::SetBoneWeight( source, 1, { 0 }, 3, 1.0f ) );
	const ModelSource::Mesh& second = source.meshes[1];
	ASSERT_EQ( second.skin.bones.size(), 1u );
	EXPECT_TRUE( IsClose( second.skin.bones[0].boneBindMatrix * second.skin.bones[0].meshBindMatrix, source.GetMeshMatrix( 1 ), 1e-4f ) );
	EXPECT_EQ( second.geometry.weights.size(), second.geometry.positions.size() );

	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	const Skeleton skeleton = PoseTestSkeleton( nullptr, 0.0, definition.skeletonData );
	for( const Matrix44& matrix : BuildTestPalette( skeleton, definition.palette ).matrices )
	{
		EXPECT_TRUE( IsClose( matrix, Matrix44(), 1e-4f ) );
	}
}

TEST( ModelOperationsTests, NormalizingMakesWeightsAddUpToOne )
{
	ModelSource source                   = MakeBoundMeshes();
	source.meshes[0].geometry.weights[0] = { VertexWeight{ 0, 0.2f }, VertexWeight{ 1, 0.2f }, VertexWeight{ 1, 0.0f } };
	ASSERT_TRUE( ModelOperations::NormalizeWeights( source, 0, { 0, 1 } ) );
	ASSERT_EQ( source.meshes[0].geometry.weights[0].size(), 2u );
	EXPECT_FLOAT_EQ( source.meshes[0].geometry.weights[0][0].weight, 0.5f );
	EXPECT_FALSE( ModelOperations::NormalizeWeights( source, 0, { 0, 1 } ) );
	EXPECT_FALSE( ModelOperations::NormalizeWeights( source, 7, { 0 } ) );
}

namespace
{
constexpr i64 kSecond = AnimationClip::kTicksPerSecond;

ModelSource MakeClipMeshes()
{
	ModelSource   source = MakeThreeMeshes();
	AnimationClip clip;
	clip.name = "wave";
	clip.stop = kSecond;
	clip.layers.push_back( AnimationClip::Layer{ "BaseLayer" } );
	source.animationLib.clips.push_back( clip );
	return source;
}

ScaledTransform GetPosedLocal( const ModelSource& source, u32 bone, double seconds )
{
	return GetClipPose( source.animationLib.clips[0], seconds, source.skeleton ).bones[bone];
}

Vec3 GetPosedPosition( const ModelSource& source, u32 bone, double seconds )
{
	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	const Skeleton skeleton = PoseTestSkeleton( &definition.animationLib.clips[0], seconds, definition.skeletonData );
	return Vec3( skeleton.GetObjectMatrix( bone ).col[3] );
}
} // namespace

TEST( ModelOperationsTests, AutoKeyKeysOnlyWhatChangedAndKeepsTheStart )
{
	ModelSource     source = MakeClipMeshes();
	const Vec3      rest   = source.skeleton.bones[1].defaultTransform.position;
	ScaledTransform local  = source.skeleton.bones[1].defaultTransform;
	local.position         = rest + Vec3( 0.0f, 3.0f, 0.0f );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( source, 0, 1, kSecond / 2, local ) );

	const std::vector<AnimationClip::Channel>& channels = source.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].target, AnimationClip::Target::Position );
	EXPECT_EQ( channels[0].bone, 1u );
	ASSERT_TRUE( channels[0].curves[1].has_value() );
	ASSERT_EQ( channels[0].curves[1]->keys.size(), 2u );
	EXPECT_EQ( channels[0].curves[1]->keys[0].time, 0 );
	EXPECT_EQ( channels[0].curves[1]->keys[1].time, kSecond / 2 );

	EXPECT_TRUE( IsClose( GetPosedPosition( source, 1, 0.0 ), Vec3( source.GetBoneMatrix( 1 ).col[3] ), 1e-4f ) );
	EXPECT_TRUE( IsClose( GetPosedPosition( source, 1, 0.5 ), Vec3( source.GetBoneMatrix( 1 ).col[3] ) + Vec3( 0.0f, 3.0f, 0.0f ), 1e-4f ) );

	local.position = rest + Vec3( 0.0f, 4.0f, 0.0f );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( source, 0, 1, kSecond / 2, local ) );
	EXPECT_EQ( source.animationLib.clips[0].layers[0].channels[0].curves[1]->keys.size(), 2u );
	EXPECT_FALSE( ModelOperations::KeyBoneTransform( source, 0, 1, kSecond / 2, local ) );
	EXPECT_FALSE( ModelOperations::KeyBoneTransform( source, 3, 1, 0, local ) );
	EXPECT_FALSE( ModelOperations::KeyBoneTransform( source, 0, 9, 0, local ) );
}

TEST( ModelOperationsTests, SetKeyKeysEverythingAsItIs )
{
	ModelSource source = MakeClipMeshes();
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( source, 0, 2, kSecond, source.skeleton.bones[2].defaultTransform, true ) );
	EXPECT_EQ( source.animationLib.clips[0].layers[0].channels.size(), 3u );
	EXPECT_EQ( ModelOperations::GetKeyTimes( source.animationLib.clips[0], 2 ), ( std::vector<i64>{ 0, kSecond } ) );
	EXPECT_TRUE( ModelOperations::GetKeyTimes( source.animationLib.clips[0], 1 ).empty() );
}

TEST( ModelOperationsTests, KeyedRotationsTakeTheNearestTurn )
{
	// Note: The key at -5 comes after one at -10, so the bone turns 5 degrees and not the long way
	ModelSource     source = MakeClipMeshes();
	ScaledTransform local  = source.skeleton.bones[1].defaultTransform;
	local.rotation         = GetQuatFromEuler( Vec3( 0.0f, 350.0f, 0.0f ) );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( source, 0, 1, 0, local ) );
	local.rotation = GetQuatFromEuler( Vec3( 0.0f, -5.0f, 0.0f ) );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( source, 0, 1, kSecond, local ) );

	const AnimationClip::Channel& rotation = source.animationLib.clips[0].layers[0].channels[0];
	ASSERT_EQ( rotation.target, AnimationClip::Target::Rotation );
	EXPECT_EQ( rotation.rotationOrder, EulerOrder::XYZ );
	const AnimationClip::Curve& yCurve = *rotation.curves[1];
	ASSERT_EQ( yCurve.keys.size(), 2u );
	EXPECT_NEAR( yCurve.keys[1].value - yCurve.keys[0].value, 5.0f, 1e-2f );
}

TEST( ModelOperationsTests, KeyingARotationKeepsTheOrderItIsAnimatedIn )
{
	ModelSource            source   = MakeClipMeshes();
	AnimationClip::Channel rotation = MakeChannel( 1, AnimationClip::Target::Rotation );
	rotation.rotationOrder          = EulerOrder::ZYX;
	source.animationLib.clips[0].layers[0].channels.push_back( rotation );

	ScaledTransform local = source.skeleton.bones[1].defaultTransform;
	local.rotation        = GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( source, 0, 1, kSecond / 2, local ) );

	const std::vector<AnimationClip::Channel>& channels = source.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].rotationOrder, EulerOrder::ZYX );
	const Quat posed = GetPosedLocal( source, 1, 0.5 ).rotation;
	for( const Vec3& axis : { Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) } )
	{
		EXPECT_TRUE( IsClose( posed.Rotate( axis ), local.rotation.Rotate( axis ), 1e-4f ) );
	}
}

TEST( ModelOperationsTests, ANewClipIsEmptyAndLastsASecond )
{
	ModelSource source                    = MakeThreeMeshes();
	source.animationLib.frameRate         = 30000.0 / 1001.0;
	const std::vector<AnimationClip>& all = source.animationLib.clips;
	EXPECT_EQ( ModelOperations::AddClip( source ), 0u );
	EXPECT_EQ( ModelOperations::AddClip( source ), 1u );
	ASSERT_EQ( all.size(), 2u );
	EXPECT_EQ( all[0].name, "Clip" );
	EXPECT_EQ( all[1].name, "Clip.001" );

	// Note: The nearest whole frame to a second, which is the 30th
	EXPECT_NEAR( all[0].GetLength(), 1.001, 1e-9 );
	EXPECT_TRUE( ModelOperations::GetKeyTimes( all[0], ModelSource::kNoIndex ).empty() );
	EXPECT_TRUE( IsClose( GetPosedPosition( source, 1, 0.5 ), Vec3( source.GetBoneMatrix( 1 ).col[3] ), 1e-5f ) );

	ModelSource empty;
	EXPECT_EQ( ModelOperations::AddClip( empty ), ModelSource::kNoIndex );
}

TEST( ModelOperationsTests, ADuplicatedClipHasItsOwnKeys )
{
	ModelSource source = MakeClipMeshes();
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( source, 0, 1, kSecond / 2, source.skeleton.bones[1].defaultTransform, true ) );
	ASSERT_EQ( ModelOperations::DuplicateClip( source, 0 ), 1u );
	EXPECT_EQ( ModelOperations::DuplicateClip( source, 5 ), ModelSource::kNoIndex );

	const std::vector<AnimationClip>& clips = source.animationLib.clips;
	EXPECT_EQ( clips[1].name, "wave.001" );
	EXPECT_EQ( clips[1].stop, clips[0].stop );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clips[1], 1 ), ModelOperations::GetKeyTimes( clips[0], 1 ) );

	ASSERT_TRUE( ModelOperations::DeleteKeys( source, 1, 1, kSecond / 2 ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clips[0], 1 ), ( std::vector<i64>{ 0, kSecond / 2 } ) );
}

TEST( ModelOperationsTests, ClipNamesArentEmptyOrRepeated )
{
	ModelSource source = MakeClipMeshes();
	ModelOperations::AddClip( source );
	EXPECT_FALSE( ModelOperations::RenameClip( source, 1, "" ) );
	EXPECT_FALSE( ModelOperations::RenameClip( source, 1, "wave" ) );
	EXPECT_FALSE( ModelOperations::RenameClip( source, 2, "walk" ) );
	EXPECT_TRUE( ModelOperations::RenameClip( source, 1, "walk" ) );
	EXPECT_EQ( source.animationLib.clips[0].name, "wave" );
	EXPECT_EQ( source.animationLib.clips[1].name, "walk" );
}

TEST( ModelOperationsTests, AClipCanBeDeleted )
{
	ModelSource source = MakeClipMeshes();
	ModelOperations::AddClip( source );
	EXPECT_FALSE( ModelOperations::DeleteClip( source, 2 ) );
	EXPECT_TRUE( ModelOperations::DeleteClip( source, 0 ) );
	ASSERT_EQ( source.animationLib.clips.size(), 1u );
	EXPECT_EQ( source.animationLib.clips[0].name, "Clip" );
}

namespace
{
// Note: Moves bone 1 up and down in a second. It starts in the middle of its way up, where it is the fastest, and doesn't end where it starts
ModelSource MakeLoop()
{
	ModelSource            source  = MakeClipMeshes();
	AnimationClip::Channel channel = MakeChannel( 1, AnimationClip::Target::Position );
	AnimationClip::Curve   curve;
	const float            kValues[] = { 0.0f, 1.0f, 0.0f, -1.0f };
	for( int i = 0; i < 4; ++i )
	{
		curve.keys.push_back( AnimationClip::Key{ kSecond / 4 * i, kValues[i], AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto } );
	}
	channel.curves[1] = curve;
	source.animationLib.clips[0].layers[0].channels.push_back( channel );
	return source;
}

const AnimationClip::Curve& GetLoopCurve( const ModelSource& source )
{
	return *source.animationLib.clips[0].layers[0].channels[0].curves[1];
}
} // namespace

TEST( ModelOperationsTests, MatchedEndsLoopAtTheSameSpeed )
{
	ModelSource                 source  = MakeLoop();
	const AnimationClip::Curve& curve   = GetLoopCurve( source );
	auto                        getStep = [&curve]( i64 from ) { return curve.Sample( from + kSecond / 100 ) - curve.Sample( from ); };
	EXPECT_NEAR( getStep( 0 ), 0.0f, 0.01f );
	ASSERT_TRUE( ModelOperations::MatchClipEnds( source, 0 ) );

	ASSERT_EQ( curve.keys.size(), 5u );
	EXPECT_EQ( curve.keys[4].time, kSecond );
	EXPECT_FLOAT_EQ( curve.keys[4].value, curve.keys[0].value );

	// Note: The slope of the keys at both sides, which go from -1 to 1 in half a second
	EXPECT_NEAR( curve.GetLeavingSlope( 0 ), 4.0, 1e-4 );
	EXPECT_NEAR( curve.GetArrivingSlope( 4 ), 4.0, 1e-4 );
	EXPECT_NEAR( getStep( 0 ), 0.04f, 0.002f );
	EXPECT_NEAR( getStep( kSecond - kSecond / 100 ), getStep( 0 ), 0.001f );

	// Note: The keys in the middle stay
	EXPECT_FLOAT_EQ( curve.Sample( kSecond / 4 ), 1.0f );
	EXPECT_FLOAT_EQ( curve.Sample( kSecond * 3 / 4 ), -1.0f );

	EXPECT_FALSE( ModelOperations::MatchClipEnds( source, 0 ) );
	EXPECT_FALSE( ModelOperations::MatchClipEnds( source, 1 ) );
}

TEST( ModelOperationsTests, MatchedEndsKeepWholeTurns )
{
	// Note: A wheel that turns a bit less than twice, and the same curve as a position
	ModelSource             source   = MakeLoop();
	AnimationClip::Channel& position = source.animationLib.clips[0].layers[0].channels[0];
	position.curves[1]->keys         = { AnimationClip::Key{ 0, 10.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ kSecond, 700.0f, AnimationClip::Key::kLinear } };
	AnimationClip::Channel rotation  = position;
	rotation.target                  = AnimationClip::Target::Rotation;
	source.animationLib.clips[0].layers[0].channels.push_back( rotation );
	ASSERT_TRUE( ModelOperations::MatchClipEnds( source, 0 ) );

	const std::vector<AnimationClip::Channel>& channels = source.animationLib.clips[0].layers[0].channels;
	EXPECT_FLOAT_EQ( channels[0].curves[1]->keys[1].value, 10.0f );
	EXPECT_FLOAT_EQ( channels[1].curves[1]->keys[1].value, 730.0f );

	// Note: Linear keys stay linear
	EXPECT_EQ( channels[1].curves[1]->keys[0].flags, AnimationClip::Key::kLinear );
}

TEST( ModelOperationsTests, MatchedEndsUseTheTimesOfTheClip )
{
	// Note: The clip plays from the first quarter to the third, with keys outside
	ModelSource    source = MakeLoop();
	AnimationClip& clip   = source.animationLib.clips[0];
	clip.start            = kSecond / 8;
	clip.stop             = kSecond * 5 / 8;
	ASSERT_TRUE( ModelOperations::MatchClipEnds( source, 0 ) );

	const AnimationClip::Curve& curve = GetLoopCurve( source );
	EXPECT_FLOAT_EQ( curve.Sample( clip.start ), curve.Sample( clip.stop ) );
	EXPECT_FLOAT_EQ( curve.keys.front().value, 0.0f );
	EXPECT_FLOAT_EQ( curve.keys.back().value, -1.0f );
	EXPECT_EQ( curve.keys.size(), 6u );

	// Note: One key is always the same, so there is nothing to match
	source.animationLib.clips[0].layers[0].channels[0].curves[1]->keys.resize( 1 );
	EXPECT_FALSE( ModelOperations::MatchClipEnds( source, 0 ) );
}

TEST( ModelOperationsTests, MarksStayInOrderOfTime )
{
	ModelSource                             source = MakeClipMeshes();
	const std::vector<AnimationClip::Mark>& marks  = source.animationLib.clips[0].marks;
	EXPECT_TRUE( ModelOperations::AddMark( source, 0, "late", kSecond ) );
	EXPECT_TRUE( ModelOperations::AddMark( source, 0, "early", 0 ) );
	EXPECT_TRUE( ModelOperations::AddMark( source, 0, "late", kSecond / 2 ) );
	EXPECT_FALSE( ModelOperations::AddMark( source, 0, "", 0 ) );
	EXPECT_FALSE( ModelOperations::AddMark( source, 5, "none", 0 ) );
	EXPECT_EQ( marks, ( std::vector<AnimationClip::Mark>{ { "early", 0 }, { "late", kSecond / 2 }, { "late", kSecond } } ) );

	EXPECT_TRUE( ModelOperations::MoveMark( source, 0, 0, kSecond * 3 / 4 ) );
	EXPECT_FALSE( ModelOperations::MoveMark( source, 0, 0, kSecond / 2 ) );
	EXPECT_TRUE( ModelOperations::RenameMark( source, 0, 0, "first" ) );
	EXPECT_FALSE( ModelOperations::RenameMark( source, 0, 0, "first" ) );
	EXPECT_FALSE( ModelOperations::RenameMark( source, 0, 0, "" ) );
	EXPECT_EQ( marks, ( std::vector<AnimationClip::Mark>{ { "first", kSecond / 2 }, { "early", kSecond * 3 / 4 }, { "late", kSecond } } ) );

	// Note: A copy has its own
	ASSERT_EQ( ModelOperations::DuplicateClip( source, 0 ), 1u );
	EXPECT_TRUE( ModelOperations::DeleteMark( source, 1, 1 ) );
	EXPECT_FALSE( ModelOperations::DeleteMark( source, 1, 2 ) );
	EXPECT_EQ( source.animationLib.clips[0].marks.size(), 3u );
	EXPECT_EQ( source.animationLib.clips[1].marks, ( std::vector<AnimationClip::Mark>{ { "first", kSecond / 2 }, { "late", kSecond } } ) );
}

TEST( ModelOperationsTests, FindStepsFindsWhenTheFeetPassAndTheirSpeed )
{
	ModelSource humanoid;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "characters/humanoid/humanoid.fbx", humanoid ) );
	const u32 left  = humanoid.FindBone( "Foot.L" );
	const u32 right = humanoid.FindBone( "Foot.R" );

	struct Expected
	{
		const char* clip;
		float       speed;
		double      phase;
	};
	for( const Expected& expected : { Expected{ "walk", 1.4f, 0.274 }, Expected{ "jog", 2.5f, 0.211 }, Expected{ "run", 4.0f, 0.159 } } )
	{
		SCOPED_TRACE( expected.clip );
		const u64      index = static_cast<u64>( humanoid.animationLib.FindClip( expected.clip ) - humanoid.animationLib.clips.data() );
		AnimationClip& clip  = humanoid.animationLib.clips[index];
		clip.groundSpeed     = 0.0f;
		clip.marks           = { { "sound", 0 }, { "feetTogether", 5 } };
		ASSERT_TRUE( ModelOperations::FindSteps( humanoid, index, left, right ) );
		EXPECT_FLOAT_EQ( clip.groundSpeed, expected.speed );

		// Note: The old marks with that name go away, and the others stay
		ASSERT_EQ( clip.marks.size(), 3u );
		EXPECT_EQ( clip.marks[0].name, "sound" );
		for( int step = 0; step < 2; ++step )
		{
			const AnimationClip::Mark& mark = clip.marks[step + 1];
			EXPECT_EQ( mark.name, "feetTogether" );
			EXPECT_NEAR( static_cast<double>( mark.time - clip.start ) / static_cast<double>( clip.stop - clip.start ), expected.phase + 0.5 * step, 0.002 );
		}
	}

	// Note: In the others the feet stay in place or don't touch the ground, and nothing changes
	for( const char* name : { "idle", "wave", "land" } )
	{
		SCOPED_TRACE( name );
		const u64           index = static_cast<u64>( humanoid.animationLib.FindClip( name ) - humanoid.animationLib.clips.data() );
		const AnimationClip clip  = humanoid.animationLib.clips[index];
		EXPECT_FALSE( ModelOperations::FindSteps( humanoid, index, left, right ) );
		EXPECT_EQ( humanoid.animationLib.clips[index].marks, clip.marks );
		EXPECT_EQ( humanoid.animationLib.clips[index].groundSpeed, clip.groundSpeed );
	}
	EXPECT_FALSE( ModelOperations::FindSteps( humanoid, 0, left, left ) );
	EXPECT_FALSE( ModelOperations::FindSteps( humanoid, 0, left, 9999 ) );
	EXPECT_FALSE( ModelOperations::FindSteps( humanoid, 9999, left, right ) );
}

TEST( ModelOperationsTests, KeysCanBeDeletedAndMoved )
{
	ModelSource source = MakeClipMeshes();
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( source, 0, 1, kSecond / 2, source.skeleton.bones[1].defaultTransform, true ) );
	ASSERT_TRUE( ModelOperations::KeyBoneTransform( source, 0, 2, kSecond / 2, source.skeleton.bones[2].defaultTransform, true ) );

	const AnimationClip& clip = source.animationLib.clips[0];
	ASSERT_TRUE( ModelOperations::MoveKeys( source, 0, 1, kSecond / 2, kSecond / 4 ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clip, 1 ), ( std::vector<i64>{ 0, kSecond / 4 } ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clip, 2 ), ( std::vector<i64>{ 0, kSecond / 2 } ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clip, ModelSource::kNoIndex ), ( std::vector<i64>{ 0, kSecond / 4, kSecond / 2 } ) );

	ASSERT_TRUE( ModelOperations::MoveKeys( source, 0, 1, kSecond / 4, 0 ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clip, 1 ), ( std::vector<i64>{ 0 } ) );
	EXPECT_FALSE( ModelOperations::MoveKeys( source, 0, 1, kSecond / 4, 0 ) );

	ASSERT_TRUE( ModelOperations::DeleteKeys( source, 0, ModelSource::kNoIndex, 0 ) );
	EXPECT_EQ( ModelOperations::GetKeyTimes( clip, ModelSource::kNoIndex ), ( std::vector<i64>{ kSecond / 2 } ) );
	EXPECT_FALSE( ModelOperations::DeleteKeys( source, 0, ModelSource::kNoIndex, 0 ) );
	EXPECT_FALSE( ModelOperations::DeleteKeys( source, 4, ModelSource::kNoIndex, 0 ) );
}

TEST( ModelOperationsTests, AddedMeshesGetBlenderNamesAtTheOriginInMeters )
{
	ModelSource source;
	source.skeleton.rootMatrix = MakeScale( Vec3( 0.01f, 0.01f, 0.01f ) ) * GetMatrix44FromEuler( Vec3( -90.0f, 0.0f, 0.0f ), EulerOrder::XYZ );

	const u32 first  = ModelOperations::AddMesh( source, "Cube", PolygonPrimitives::MakeCube( 2.0f ) );
	const u32 second = ModelOperations::AddMesh( source, "Cube", PolygonPrimitives::MakeCube( 2.0f ) );
	ASSERT_NE( first, ModelSource::kNoIndex );
	ASSERT_NE( second, ModelSource::kNoIndex );
	EXPECT_EQ( source.skeleton.bones[first].name, "Cube" );
	EXPECT_EQ( source.skeleton.bones[second].name, "Cube.001" );
	EXPECT_EQ( source.meshes[1].name, "Cube.001" );

	// Note: For any units and axes of the file, the cube is two meters wide with Y up
	EXPECT_TRUE( IsClose( source.GetMeshMatrix( 0 ), Matrix44(), 1e-5f ) );
	EXPECT_TRUE( IsClose( source.GetBoneMatrix( second ), Matrix44(), 1e-5f ) );

	source.skeleton.rootMatrix = MakeScale( Vec3( 1.0f, 0.0f, 1.0f ) );
	EXPECT_EQ( ModelOperations::AddMesh( source, "Cube", PolygonPrimitives::MakeCube( 2.0f ) ), ModelSource::kNoIndex );
	EXPECT_EQ( source.meshes.size(), 2u );
}

TEST( ModelOperationsTests, AddedMeshesGoWhereTheyAreAsked )
{
	ModelSource source;
	source.skeleton.rootMatrix = MakeScale( Vec3( 0.01f, 0.01f, 0.01f ) ) * GetMatrix44FromEuler( Vec3( -90.0f, 0.0f, 0.0f ), EulerOrder::XYZ );

	const u32 bone = ModelOperations::AddMesh( source, "Cube", PolygonPrimitives::MakeCube( 2.0f ), MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) );
	ASSERT_NE( bone, ModelSource::kNoIndex );
	EXPECT_TRUE( IsClose( source.GetBoneMatrix( bone ), MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ), 1e-5f ) );
}

namespace
{
std::vector<Vec3> GetCorners( const PolygonMesh& mesh, u32 polygonIndex )
{
	std::vector<Vec3> corners;
	const Polygon&    polygon = mesh.polygons[polygonIndex];
	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		corners.push_back( mesh.positions[mesh.vertices[polygon.firstVertex + i].position] );
	}
	return corners;
}

u32 FindFaceFacing( const PolygonMesh& mesh, const Vec3& direction )
{
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		if( Dot( GetPolygonNormal( GetCorners( mesh, polygonIndex ) ), direction ) > 0.999f )
			return polygonIndex;
	}
	return ~0u;
}

Vec3 GetDirection( const Matrix44& matrix, const Vec3& direction )
{
	return TransformPoint( matrix, direction ) - TransformPoint( matrix, Vec3::V_Zero );
}

u64 CountPolygonsOf( const PolygonMesh& mesh, u32 vertexCount )
{
	return std::count_if( mesh.polygons.begin(), mesh.polygons.end(), [vertexCount]( const Polygon& polygon ) { return polygon.vertexCount == vertexCount; } );
}
} // namespace

TEST( ModelOperationsTests, AShapeOnAFloorSitsOnItSquareToTheAxes )
{
	PrimitiveParameters sphere = PrimitiveParameters::Make( PrimitiveShape::UVSphere );
	const Matrix44      placed = ModelOperations::PlaceOnFace( { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ), Vec3( 1.0f, 0.0f, 1.0f ), Vec3( 3.0f, 0.0f, 0.0f ) }, sphere );
	EXPECT_TRUE( IsClose( placed, MakeTranslation( Vec3( 1.0f, 1.0f, 0.5f ) ), 1e-5f ) );
	EXPECT_FLOAT_EQ( sphere.radius, 1.0f );
}

TEST( ModelOperationsTests, ACubeOnASideFaceStandsOutAlongItsNormalWithTheFacesWidthAndDepth )
{
	const PolygonMesh   cube  = PolygonPrimitives::MakeBox( Vec3( 2.0f, 4.0f, 6.0f ) );
	const u32           side  = FindFaceFacing( cube, Vec3( 1.0f, 0.0f, 0.0f ) );
	PrimitiveParameters added = PrimitiveParameters::Make( PrimitiveShape::Cube );
	added.size                = Vec3( 1.0f, 3.0f, 1.0f );
	ASSERT_NE( side, ~0u );
	const Matrix44 placed = ModelOperations::PlaceOnFace( GetCorners( cube, side ), added );

	// Note: The bottom is on the middle of the face and up is +X. The sides have the 4 by 6 of the face, in any order
	EXPECT_TRUE( IsClose( TransformPoint( placed, Vec3( 0.0f, -1.5f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetDirection( placed, Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_FLOAT_EQ( added.size.y, 3.0f );
	EXPECT_FLOAT_EQ( Min( added.size.x, added.size.z ), 4.0f );
	EXPECT_FLOAT_EQ( Max( added.size.x, added.size.z ), 6.0f );

	// Note: Each corner of the bottom of the new cube is a corner of the face
	const PolygonMesh       made    = PolygonPrimitives::Make( added );
	const std::vector<Vec3> corners = GetCorners( cube, side );
	for( const Vec3& corner : GetCorners( made, FindFaceFacing( made, Vec3( 0.0f, -1.0f, 0.0f ) ) ) )
	{
		const Vec3 moved = TransformPoint( placed, corner );
		EXPECT_TRUE( std::any_of( corners.begin(), corners.end(), [&moved]( const Vec3& other ) { return IsClose( moved, other, 1e-4f ); } ) );
	}
}

TEST( ModelOperationsTests, ACapsuleOnACylindersTopIsLongEnoughForItsEnds )
{
	const PolygonMesh   below = PolygonPrimitives::MakeCylinder( 1.5f, 2.0f, 12 );
	PrimitiveParameters added = PrimitiveParameters::Make( PrimitiveShape::Capsule );

	const Matrix44 placed = ModelOperations::PlaceOnFace( GetCorners( below, FindFaceFacing( below, Vec3( 0.0f, 1.0f, 0.0f ) ) ), added );
	EXPECT_FLOAT_EQ( added.radius, 1.5f );
	EXPECT_EQ( added.segments, 12u );
	EXPECT_FALSE( PolygonPrimitives::Make( added ).polygons.empty() );
	EXPECT_TRUE( IsClose( TransformPoint( placed, Vec3( 0.0f, added.depth * -0.5f, 0.0f ) ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( ModelOperationsTests, ACylinderOnACylindersTopMatchesItExactly )
{
	const PolygonMesh   below = PolygonPrimitives::MakeCylinder( 0.5f, 2.0f, 12 );
	const u32           top   = FindFaceFacing( below, Vec3( 0.0f, 1.0f, 0.0f ) );
	PrimitiveParameters added = PrimitiveParameters::Make( PrimitiveShape::Cylinder );
	ASSERT_NE( top, ~0u );
	const u32      rings  = added.rings;
	const Matrix44 placed = ModelOperations::PlaceOnFace( GetCorners( below, top ), added );
	EXPECT_FLOAT_EQ( added.radius, 0.5f );
	EXPECT_EQ( added.rings, rings );
	EXPECT_EQ( added.segments, 12u );
	EXPECT_TRUE( IsClose( TransformPoint( placed, Vec3::V_Zero ), Vec3( 0.0f, 1.0f + added.depth * 0.5f, 0.0f ), 1e-5f ) );

	const PolygonMesh       made    = PolygonPrimitives::Make( added );
	const std::vector<Vec3> corners = GetCorners( below, top );
	const std::vector<Vec3> bottom  = GetCorners( made, FindFaceFacing( made, Vec3( 0.0f, -1.0f, 0.0f ) ) );
	ASSERT_EQ( bottom.size(), corners.size() );
	for( const Vec3& corner : bottom )
	{
		const Vec3 moved = TransformPoint( placed, corner );
		EXPECT_TRUE( std::any_of( corners.begin(), corners.end(), [&moved]( const Vec3& other ) { return IsClose( moved, other, 1e-4f ); } ) );
	}

	// Note: The center of a sphere goes on the face, and its equator is the outline of the face, like the end of a capsule
	PrimitiveParameters sphere = PrimitiveParameters::Make( PrimitiveShape::UVSphere );
	sphere.rings               = 15;
	const Matrix44 centered    = ModelOperations::PlaceOnFace( GetCorners( below, top ), sphere );
	EXPECT_FLOAT_EQ( sphere.radius, 0.5f );
	EXPECT_EQ( sphere.segments, 12u );
	EXPECT_EQ( sphere.rings, 16u );
	EXPECT_TRUE( IsClose( TransformPoint( centered, Vec3::V_Zero ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );
	const PolygonMesh ball      = PolygonPrimitives::Make( sphere );
	u64               onOutline = 0;
	for( const Vec3& position : ball.positions )
	{
		const Vec3 moved = TransformPoint( centered, position );
		onOutline += std::any_of( corners.begin(), corners.end(), [&moved]( const Vec3& other ) { return IsClose( moved, other, 1e-4f ); } ) ? 1 : 0;
	}
	EXPECT_EQ( onOutline, 12u );

	// Note: A cylinder on a square keeps its own sides, as a square isn't round enough
	PrimitiveParameters onSquare = PrimitiveParameters::Make( PrimitiveShape::Cylinder );
	const PolygonMesh   cube     = PolygonPrimitives::MakeCube( 2.0f );
	ModelOperations::PlaceOnFace( GetCorners( cube, FindFaceFacing( cube, Vec3( 0.0f, 1.0f, 0.0f ) ) ), onSquare );
	EXPECT_EQ( onSquare.segments, 32u );
}

TEST( ModelOperationsTests, AShapeUnderAFaceIsTurnedOverNotMirrored )
{
	PrimitiveParameters sphere = PrimitiveParameters::Make( PrimitiveShape::UVSphere );
	const Matrix44      placed = ModelOperations::PlaceOnFace( { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ) }, sphere );
	const Vec3          x      = GetDirection( placed, Vec3( 1.0f, 0.0f, 0.0f ) );
	const Vec3          y      = GetDirection( placed, Vec3( 0.0f, 1.0f, 0.0f ) );
	const Vec3          z      = GetDirection( placed, Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( y, Vec3( 0.0f, -1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Cross( x, y ), z, 1e-5f ) );
}

TEST( ModelOperationsTests, SubdividingACubesSideCutsItIntoBandsAcrossItsUprightSides )
{
	PolygonMesh cube  = PolygonPrimitives::MakeCube( 2.0f );
	const u32   front = FindFaceFacing( cube, Vec3( 0.0f, 0.0f, 1.0f ) );
	ASSERT_NE( front, ~0u );
	std::vector<u32> bands;
	ASSERT_TRUE( ModelOperations::SubdivideFaces( cube, { front }, 2, ModelOperations::CutAxis::Auto, 30.0f, bands ) );
	ExpectValidIndices( cube );

	// Note: The face has three equal bands, and the faces at the sides get the two new vertices on the side they share
	ASSERT_EQ( bands.size(), 3u );
	EXPECT_EQ( cube.polygons.size(), 8u );
	EXPECT_EQ( cube.positions.size(), 12u );
	EXPECT_EQ( CountPolygonsOf( cube, 6 ), 2u );
	for( const u32 band : bands )
	{
		const std::vector<Vec3> corners = GetCorners( cube, band );
		ASSERT_EQ( corners.size(), 4u );
		const auto [low, high] = std::minmax_element( corners.begin(), corners.end(), []( const Vec3& a, const Vec3& b ) { return a.y < b.y; } );
		EXPECT_NEAR( high->y - low->y, 2.0f / 3.0f, 1e-5f );
		EXPECT_GT( Dot( GetPolygonNormal( corners ), Vec3( 0.0f, 0.0f, 1.0f ) ), 0.999f );
	}

	// Note: Along X, the cut crosses the top and bottom sides instead
	PolygonMesh across = PolygonPrimitives::MakeCube( 2.0f );
	ASSERT_TRUE( ModelOperations::SubdivideFaces( across, { front }, 1, ModelOperations::CutAxis::X, 30.0f, bands ) );
	EXPECT_EQ( bands.size(), 2u );
	EXPECT_EQ( CountPolygonsOf( across, 5 ), 2u );
	const std::vector<Vec3> topCorners = GetCorners( across, FindFaceFacing( across, Vec3( 0.0f, 1.0f, 0.0f ) ) );
	EXPECT_EQ( topCorners.size(), 5u );
}

TEST( ModelOperationsTests, SubdividingACylindersSidesCutsRingsAllRound )
{
	PolygonMesh      cylinder = PolygonPrimitives::MakeCylinder( 1.0f, 2.0f, 32 );
	std::vector<u32> sides;
	for( u32 polygonIndex = 0; polygonIndex < cylinder.polygons.size(); ++polygonIndex )
	{
		if( cylinder.polygons[polygonIndex].vertexCount == 4 )
		{
			sides.push_back( polygonIndex );
		}
	}
	std::vector<u32> bands;
	ASSERT_TRUE( ModelOperations::SubdivideFaces( cylinder, sides, 2, ModelOperations::CutAxis::Auto, 30.0f, bands ) );
	ExpectValidIndices( cylinder );

	// Note: The result is like a cylinder made with three rings, and the caps don't change
	const PolygonMesh banded = PolygonPrimitives::MakeCylinder( 1.0f, 2.0f, 32, 3 );
	EXPECT_EQ( bands.size(), 96u );
	EXPECT_EQ( cylinder.polygons.size(), banded.polygons.size() );
	EXPECT_EQ( cylinder.positions.size(), banded.positions.size() );
	EXPECT_EQ( ModelOperations::GetEdges( cylinder ).size(), ModelOperations::GetEdges( banded ).size() );
	EXPECT_EQ( CountPolygonsOf( cylinder, 32 ), 2u );
}

TEST( ModelOperationsTests, SubdividingNeedsACutAndAQuad )
{
	PolygonMesh      cube = PolygonPrimitives::MakeCube( 2.0f );
	std::vector<u32> bands;
	EXPECT_FALSE( ModelOperations::SubdivideFaces( cube, { 0 }, 0, ModelOperations::CutAxis::Auto, 30.0f, bands ) );
	EXPECT_FALSE( ModelOperations::SubdivideFaces( cube, {}, 2, ModelOperations::CutAxis::Auto, 30.0f, bands ) );
	ASSERT_TRUE( ModelOperations::Triangulate( cube ) > 0 );
	EXPECT_FALSE( ModelOperations::SubdivideFaces( cube, { 0, 1, 2 }, 2, ModelOperations::CutAxis::Auto, 30.0f, bands ) );
	EXPECT_EQ( cube.polygons.size(), 12u );
}

TEST( ModelOperationsTests, JoiningMovesTheOtherMeshesIntoTheTargetWhereTheyAre )
{
	ModelSource source;
	ModelOperations::AddMesh( source, "Cube", PolygonPrimitives::MakeCube( 2.0f ), MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) ) );
	ModelOperations::AddMesh( source, "Cube", PolygonPrimitives::MakeCube( 2.0f ), MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ) );
	ModelOperations::AddMesh( source, "Other", PolygonPrimitives::MakeCube( 2.0f ) );

	const u32 joined = ModelOperations::JoinMeshes( source, 1, { 0 } );
	ASSERT_EQ( joined, 0u );
	ASSERT_EQ( source.meshes.size(), 2u );
	EXPECT_EQ( source.GetBoneCount(), 2u );
	EXPECT_EQ( source.meshes[0].name, "Cube.001" );
	EXPECT_EQ( source.meshes[1].name, "Other" );

	// Note: The first cube is still at X 1, which is under the bone of the target at Y 2
	const PolygonMesh& geometry = source.meshes[0].geometry;
	EXPECT_EQ( geometry.positions.size(), 16u );
	EXPECT_EQ( geometry.polygons.size(), 12u );
	ExpectValidIndices( geometry );
	for( u32 i = 8; i < 16; ++i )
	{
		const Vec3 placed = TransformPoint( source.GetMeshMatrix( 0 ), geometry.positions[i] );
		EXPECT_NEAR( fabsf( placed.x - 1.0f ), 1.0f, 1e-5f );
		EXPECT_NEAR( fabsf( placed.y ), 1.0f, 1e-5f );
	}
	EXPECT_EQ( ModelOperations::JoinMeshes( source, 0, { 0, 7 } ), ModelSource::kNoIndex );
}

TEST( ModelOperationsTests, JoiningCarriesWeightsByTheirBone )
{
	ModelSource source;
	ModelOperations::AddMesh( source, "Body", PolygonPrimitives::MakeCube( 2.0f ) );
	ModelOperations::AddMesh( source, "Hand", PolygonPrimitives::MakeCube( 1.0f ) );
	const u32 arm = source.AddBone( "Arm", ModelSource::kNoIndex, ScaledTransform(), true );

	ModelSource::Mesh&    hand = source.meshes[1];
	ModelSource::SkinBone skinBone;
	skinBone.bone = arm;
	hand.skin.bones.push_back( skinBone );
	hand.geometry.weights.assign( hand.geometry.positions.size(), { VertexWeight{ 0, 1.0f } } );

	ASSERT_EQ( ModelOperations::JoinMeshes( source, 0, { 1 } ), 0u );
	const ModelSource::Mesh& body = source.meshes[0];
	ASSERT_EQ( body.skin.bones.size(), 1u );
	EXPECT_EQ( source.skeleton.bones[body.skin.bones[0].bone].name, "Arm" );
	ASSERT_EQ( body.geometry.weights.size(), 16u );
	EXPECT_TRUE( body.geometry.weights[0].empty() );
	EXPECT_TRUE( ( body.geometry.weights[8] == std::vector<VertexWeight>{ VertexWeight{ 0, 1.0f } } ) );
}

TEST( ModelOperationsTests, WeldingStackedCylindersLeavesOneClosedShape )
{
	ModelSource source;
	ModelOperations::AddMesh( source, "Cylinder", PolygonPrimitives::MakeCylinder( 1.0f, 2.0f, 32 ) );
	ModelOperations::AddMesh( source, "Cylinder", PolygonPrimitives::MakeCylinder( 1.0f, 2.0f, 32 ), MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ) );
	const u32 joined = ModelOperations::JoinMeshes( source, 0, { 1 } );
	ASSERT_NE( joined, ModelSource::kNoIndex );

	// Note: The two caps where the cylinders meet are on the same positions, so both are removed
	PolygonMesh& geometry = source.meshes[joined].geometry;
	EXPECT_EQ( ModelOperations::MergeByDistance( geometry, 1e-4f, 30.0f ), 32u );
	EXPECT_EQ( ModelOperations::RemoveDoubledFaces( geometry ), 2u );
	ModelOperations::RemoveUnused( geometry );
	EXPECT_EQ( geometry.polygons.size(), 66u );
	EXPECT_EQ( geometry.positions.size(), 96u );
	EXPECT_EQ( CountPolygonsOf( geometry, 32 ), 2u );
	ExpectValidIndices( geometry );
	ExpectClosed( geometry );
	EXPECT_EQ( ModelOperations::RemoveDoubledFaces( geometry ), 0u );
}

TEST( ModelOperationsTests, MergingByDistanceCanTakeOnlyTheListedVertices )
{
	// Note: Three cylinders on top of each other in one mesh. The list only has the lower ring where two of them meet
	ModelSource source;
	for( int i = 0; i < 3; ++i )
	{
		ModelOperations::AddMesh( source, "Cylinder", PolygonPrimitives::MakeCylinder( 1.0f, 2.0f, 32 ), MakeTranslation( Vec3( 0.0f, 2.0f * static_cast<float>( i ), 0.0f ) ) );
	}
	const u32 joined = ModelOperations::JoinMeshes( source, 0, { 1, 2 } );
	ASSERT_NE( joined, ModelSource::kNoIndex );
	PolygonMesh&     geometry = source.meshes[joined].geometry;
	std::vector<u32> ring;
	for( u32 position = 0; position < geometry.positions.size(); ++position )
	{
		if( fabsf( geometry.positions[position].y - 1.0f ) < 1e-4f )
		{
			ring.push_back( position );
		}
	}
	ASSERT_EQ( ring.size(), 64u );

	EXPECT_EQ( ModelOperations::MergeByDistance( geometry, 1e-4f, 30.0f, ring ), 32u );
	EXPECT_EQ( ModelOperations::RemoveDoubledFaces( geometry ), 2u );
	EXPECT_EQ( geometry.positions.size(), 160u );
	EXPECT_EQ( CountPolygonsOf( geometry, 32 ), 4u );
	ExpectValidIndices( geometry );
}

TEST( ModelOperationsTests, MovingAPivotLeavesTheMeshAndItsChildrenWhereTheyAre )
{
	ModelSource source;
	const u32   bone                              = ModelOperations::AddMesh( source, "Cylinder", PolygonPrimitives::MakeCylinder( 1.0f, 2.0f, 8 ), MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) ) );
	const u32   child                             = ModelOperations::AddMesh( source, "Sphere", PolygonPrimitives::MakeUVSphere( 1.0f, 8, 4 ), MakeTranslation( Vec3( 1.0f, 3.0f, 0.0f ) ) );
	source.skeleton.bones[child].parent           = bone;
	source.skeleton.bones[child].defaultTransform = ScaledTransform( Vec3( 0.0f, 3.0f, 0.0f ), Quat(), Vec3::V_One );

	auto placedPositions = [&source]( u32 meshIndex ) {
		std::vector<Vec3> placed;
		for( const Vec3& position : source.meshes[meshIndex].geometry.positions )
		{
			placed.push_back( TransformPoint( source.GetMeshMatrix( meshIndex ), position ) );
		}
		return placed;
	};
	const std::vector<Vec3> before      = placedPositions( 0 );
	const Matrix44          childBefore = source.GetBoneMatrix( child );

	// Note: The pivot goes to the bottom, for a bone turned 90 degrees around Z
	const Matrix44 pivot = ModelOperations::GetGeometryPivot( source, 0, true );
	EXPECT_TRUE( IsClose( Vec3( pivot.col[3] ), Vec3( 1.0f, -1.0f, 0.0f ), 1e-5f ) );
	const Matrix44 turned = pivot * GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ), Vec3::V_One ) );
	ASSERT_TRUE( ModelOperations::SetMeshPivot( source, 0, turned ) );

	EXPECT_TRUE( IsClose( source.GetMeshMatrix( 0 ), turned, 1e-5f ) );
	const std::vector<Vec3> after = placedPositions( 0 );
	for( u64 i = 0; i < before.size(); ++i )
	{
		EXPECT_TRUE( IsClose( after[i], before[i], 1e-4f ) );
	}
	EXPECT_TRUE( IsClose( source.GetBoneMatrix( child ), childBefore, 1e-4f ) );

	// Note: The vertices of a skinned mesh follow its skin and not its bone
	source.meshes[1].skin.bones.push_back( ModelSource::SkinBone{ bone } );
	EXPECT_FALSE( ModelOperations::SetMeshPivot( source, 1, Matrix44() ) );
}

TEST( ModelOperationsTests, DeletingAFaceKeepsTheVerticesOthersUse )
{
	PolygonMesh cube = PolygonPrimitives::MakeCube( 2.0f );
	ASSERT_TRUE( ModelOperations::DeleteFaces( cube, { 5 } ) );

	EXPECT_EQ( cube.polygons.size(), 5u );
	EXPECT_EQ( cube.positions.size(), 8u );
	EXPECT_EQ( ModelOperations::GetEdges( cube ).size(), 12u );
	ExpectValidIndices( cube );
	EXPECT_FALSE( ModelOperations::DeleteFaces( cube, {} ) );
	EXPECT_FALSE( ModelOperations::DeleteFaces( cube, { 99 } ) );
}

TEST( ModelOperationsTests, DeletingTheLastFacesLeavesAnEmptyMesh )
{
	PolygonMesh triangle = MakeTriangleGeometry( 0.0f, "" );
	ASSERT_TRUE( ModelOperations::DeleteFaces( triangle, { 0 } ) );

	EXPECT_TRUE( triangle.polygons.empty() );
	EXPECT_TRUE( triangle.vertices.empty() );
	EXPECT_TRUE( triangle.positions.empty() );

	// Note: The mesh stays without faces, like an empty object in Blender, and the model can still be drawn
	ModelSource source;
	source.AddMesh( "Empty", triangle );
	source.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ) );
	ModelDefinition      definition;
	ModelDrawData        data;
	ModelSource::Lookups lookups;
	source.Build( definition, data, &lookups );
	ASSERT_EQ( data.meshes.size(), 2u );
	EXPECT_EQ( data.indices.size(), 36u );
	EXPECT_EQ( lookups.triangleToMesh.size(), 12u );
}

TEST( ModelOperationsTests, DeletingAVertexTakesTheFacesAroundIt )
{
	PolygonMesh cube = PolygonPrimitives::MakeCube( 2.0f );
	ASSERT_TRUE( ModelOperations::DeleteVertices( cube, { 0 } ) );

	// Note: Three faces share each corner of a cube
	EXPECT_EQ( cube.polygons.size(), 3u );
	EXPECT_EQ( cube.positions.size(), 7u );
	ExpectValidIndices( cube );
}

TEST( ModelOperationsTests, DeletingAnEdgeTakesTheFacesAlongIt )
{
	PolygonMesh            cube  = PolygonPrimitives::MakeCube( 2.0f );
	const std::vector<u32> top   = GetQuadPositions( 5 );
	const std::vector<u32> right = GetQuadPositions( 3 );
	std::vector<u32>       shared;
	for( const u32 position : top )
	{
		if( std::find( right.begin(), right.end(), position ) != right.end() )
		{
			shared.push_back( position );
		}
	}
	ASSERT_EQ( shared.size(), 2u );

	ASSERT_TRUE( ModelOperations::DeleteEdges( cube, { PolygonEdge{ shared[1], shared[0] } } ) );
	EXPECT_EQ( cube.polygons.size(), 4u );
	EXPECT_EQ( cube.positions.size(), 8u );
	ExpectValidIndices( cube );
}

TEST( ModelOperationsTests, MergingAtCenterJoinsVerticesAndDropsFacesThatCollapse )
{
	PolygonMesh cube = PolygonPrimitives::MakeCube( 2.0f );
	cube.weights.resize( cube.positions.size() );
	for( u32 position = 0; position < cube.positions.size(); ++position )
	{
		cube.weights[position] = { { position % 2, 1.0f } };
	}

	// Note: The top face becomes a point, and the four faces around it become triangles that meet there
	ASSERT_TRUE( ModelOperations::MergeVertices( cube, GetQuadPositions( 5 ), false, 30.0f ) );
	EXPECT_EQ( cube.positions.size(), 5u );
	EXPECT_EQ( cube.polygons.size(), 5u );
	ExpectValidIndices( cube );
	ExpectClosed( cube );

	u32 apex = PolygonVertex::kNoIndex;
	for( u32 position = 0; position < cube.positions.size(); ++position )
	{
		if( cube.positions[position].y > 0.0f )
		{
			apex = position;
		}
	}
	ASSERT_NE( apex, PolygonVertex::kNoIndex );
	EXPECT_TRUE( IsClose( cube.positions[apex], Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );

	float total = 0.0f;
	for( const VertexWeight& weight : cube.weights[apex] )
	{
		total += weight.weight;
	}
	EXPECT_NEAR( total, 1.0f, 1e-6f );
	EXPECT_EQ( cube.weights[apex].size(), 2u );
}

TEST( ModelOperationsTests, MergeCollapseJoinsEachLinkedGroupOnItsOwn )
{
	// Note: A side of the top face and the opposite side of the bottom one, which are two groups without an edge between them
	PolygonMesh            cube   = PolygonPrimitives::MakeCube( 2.0f );
	const std::vector<u32> top    = GetQuadPositions( 5 );
	const std::vector<u32> bottom = GetQuadPositions( 4 );
	const auto             linked = [&cube]( u32 a, u32 b ) {
		const std::vector<PolygonEdge> edges = ModelOperations::GetEdges( cube );
		return std::any_of( edges.begin(), edges.end(), [a, b]( const PolygonEdge& edge ) { return ( edge.a == a && edge.b == b ) || ( edge.a == b && edge.b == a ); } );
	};
	std::vector<u32> across;
	for( u32 i = 0; i < 4 && across.empty(); ++i )
	{
		const u32 a = bottom[i];
		const u32 b = bottom[( i + 1 ) % 4];
		if( !linked( a, top[0] ) && !linked( a, top[1] ) && !linked( b, top[0] ) && !linked( b, top[1] ) )
		{
			across = { a, b };
		}
	}
	ASSERT_EQ( across.size(), 2u );
	ASSERT_TRUE( ModelOperations::MergeVertices( cube, { top[0], top[1], across[0], across[1] }, true, 30.0f ) );
	EXPECT_EQ( cube.positions.size(), 6u );
	ExpectValidIndices( cube );
	ExpectClosed( cube );

	// Note: No edge joins the opposite corners of a face, so there is nothing to collapse
	PolygonMesh other = PolygonPrimitives::MakeCube( 2.0f );
	EXPECT_FALSE( ModelOperations::MergeVertices( other, { top[0], top[2] }, true, 30.0f ) );
	EXPECT_FALSE( ModelOperations::MergeVertices( other, { top[0] }, false, 30.0f ) );
	EXPECT_EQ( other.positions.size(), 8u );
}

TEST( ModelOperationsTests, ExtrudingAFaceAddsASideAlongEachEdge )
{
	PolygonMesh cube = PolygonPrimitives::MakeCube( 2.0f );
	cube.weights.resize( cube.positions.size() );
	for( u32 position = 0; position < cube.positions.size(); ++position )
	{
		cube.weights[position] = { { position, 1.0f } };
	}

	std::vector<u32> moved;
	ASSERT_TRUE( ModelOperations::ExtrudeFaces( cube, { 5 }, false, 30.0f, moved ) );
	EXPECT_EQ( cube.polygons.size(), 10u );
	EXPECT_EQ( cube.positions.size(), 12u );
	ASSERT_EQ( moved.size(), 4u );
	ExpectValidIndices( cube );
	ExpectClosed( cube );

	// Note: The face moves with its copies, and each copy has the weights of the corner that it comes from
	for( const u32 position : moved )
	{
		EXPECT_NEAR( cube.positions[position].y, 1.0f, 1e-6f );
		ASSERT_EQ( cube.weights[position].size(), 1u );
		EXPECT_TRUE( cube.positions[cube.weights[position][0].bone] == cube.positions[position] );
		cube.positions[position].y = 2.0f;
	}
	for( u32 i = 0; i < cube.polygons[5].vertexCount; ++i )
	{
		EXPECT_NE( std::find( moved.begin(), moved.end(), cube.vertices[cube.polygons[5].firstVertex + i].position ), moved.end() );
	}

	// Note: Once it is moved out, every face of the longer box faces away from the middle
	const Vec3 middle( 0.0f, 0.5f, 0.0f );
	for( const Polygon& polygon : cube.polygons )
	{
		std::vector<Vec3> points;
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			points.push_back( cube.positions[cube.vertices[polygon.firstVertex + i].position] );
		}
		EXPECT_GT( Dot( GetPolygonNormal( points ), GetCentroid( points ) - middle ), 0.0f );
	}
}

TEST( ModelOperationsTests, ExtrudingARegionLeavesNoSideBetweenItsFaces )
{
	PolygonMesh      region = PolygonPrimitives::MakeCube( 2.0f );
	std::vector<u32> moved;
	ASSERT_TRUE( ModelOperations::ExtrudeFaces( region, { 5, 3 }, false, 30.0f, moved ) );

	// Note: Two faces that share an edge have six edges on their border
	EXPECT_EQ( region.polygons.size(), 6u + 6u );
	EXPECT_EQ( region.positions.size(), 8u + 6u );
	EXPECT_EQ( moved.size(), 6u );
	ExpectValidIndices( region );
	ExpectClosed( region );

	PolygonMesh individual = PolygonPrimitives::MakeCube( 2.0f );
	ASSERT_TRUE( ModelOperations::ExtrudeFaces( individual, { 5, 3 }, true, 30.0f, moved ) );
	EXPECT_EQ( individual.polygons.size(), 6u + 8u );
	EXPECT_EQ( individual.positions.size(), 8u + 8u );
	EXPECT_EQ( moved.size(), 8u );
	ExpectValidIndices( individual );
	ExpectClosed( individual );

	EXPECT_FALSE( ModelOperations::ExtrudeFaces( individual, {}, false, 30.0f, moved ) );
	EXPECT_TRUE( moved.empty() );
}

namespace
{
// Note: A chain of joints up along Y: Root at the origin, Elbow at 2 and Wrist at 4. There is a mesh next to it
ModelSource MakeArm()
{
	ModelSource source;
	const u32   root  = source.AddBone( "Root", ModelSource::kNoIndex, ScaledTransform(), true );
	const u32   elbow = source.AddBone( "Elbow", root, ScaledTransform( Vec3( 0.0f, 2.0f, 0.0f ), Quat(), Vec3::V_One ), true );
	source.AddBone( "Wrist", elbow, ScaledTransform( Vec3( 0.0f, 2.0f, 0.0f ), Quat(), Vec3::V_One ), true );

	PolygonMesh arm;
	arm.positions = { Vec3( 0.1f, 0.1f, 0.0f ), Vec3( 0.1f, 1.0f, 0.0f ), Vec3( 0.1f, 3.0f, 0.0f ), Vec3( 0.1f, 4.5f, 0.0f ) };
	AddPolygon( arm, { 0, 1, 2 } );
	AddPolygon( arm, { 0, 2, 3 } );
	source.AddMesh( "Arm", arm );
	return source;
}

// Note: The weight of the bone at the position, or 0 when it has none
float GetWeightOf( const ModelSource& source, u32 meshIndex, u32 position, u32 bone )
{
	float total = 0.0f;
	for( const VertexWeight& weight : source.meshes[meshIndex].geometry.weights[position] )
	{
		total += source.meshes[meshIndex].skin.bones[weight.bone].bone == bone ? weight.weight : 0.0f;
	}
	return total;
}

u32 GetHeaviestBone( const ModelSource& source, u32 meshIndex, u32 position )
{
	const std::vector<VertexWeight>& weights = source.meshes[meshIndex].geometry.weights[position];
	const VertexWeight*              best    = nullptr;
	for( const VertexWeight& weight : weights )
	{
		best = best == nullptr || weight.weight > best->weight ? &weight : best;
	}
	return best != nullptr ? source.meshes[meshIndex].skin.bones[best->bone].bone : ModelSource::kNoIndex;
}
} // namespace

TEST( ModelOperationsTests, ParentingKeepsTheBoneWhereItIs )
{
	ModelSource source                                    = MakeArm();
	const u32   mesh                                      = source.meshes[0].bone;
	source.skeleton.bones[mesh].defaultTransform.position = Vec3( 5.0f, 1.0f, 0.0f );
	source.skeleton.bones[1].defaultTransform.rotation    = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 30.0f ) );
	const Matrix44 before                                 = source.GetBoneMatrix( mesh );

	ASSERT_TRUE( ModelOperations::SetBoneParent( source, mesh, 1 ) );
	EXPECT_EQ( source.skeleton.bones[mesh].parent, 1u );
	EXPECT_TRUE( IsClose( source.GetBoneMatrix( mesh ), before, 1e-5f ) );

	// Note: Nothing changes when it is already the parent, or when the parent would be under the bone
	EXPECT_FALSE( ModelOperations::SetBoneParent( source, mesh, 1 ) );
	EXPECT_FALSE( ModelOperations::SetBoneParent( source, 0, 2 ) );
	EXPECT_FALSE( ModelOperations::SetBoneParent( source, 1, 1 ) );
	EXPECT_FALSE( ModelOperations::SetBoneParent( source, 9, 1 ) );

	ASSERT_TRUE( ModelOperations::SetBoneParent( source, mesh, ModelSource::kNoIndex ) );
	EXPECT_EQ( source.skeleton.bones[mesh].parent, SkeletonData::kNoParent );
	EXPECT_TRUE( IsClose( source.GetBoneMatrix( mesh ), before, 1e-5f ) );
}

TEST( ModelOperationsTests, AParentedMeshFollowsItsBone )
{
	ModelSource source = MakeArm();
	const u32   mesh   = source.meshes[0].bone;
	ASSERT_TRUE( ModelOperations::SetBoneParent( source, mesh, 1 ) );

	source.skeleton.bones[1].defaultTransform.position += Vec3( 0.0f, 0.0f, 3.0f );
	EXPECT_TRUE( IsClose( Vec3( source.GetMeshMatrix( 0 ).col[3] ), Vec3( 0.0f, 0.0f, 3.0f ), 1e-6f ) );
}

TEST( ModelOperationsTests, AutomaticWeightsGoToTheNearestJoints )
{
	ModelSource source = MakeArm();
	ASSERT_TRUE( ModelOperations::SetAutomaticWeights( source, 0 ) );

	// Note: A vertex next to a bone follows the joint that moves it, and one after the last joint follows that joint
	EXPECT_EQ( GetHeaviestBone( source, 0, 0 ), 0u );
	EXPECT_EQ( GetHeaviestBone( source, 0, 1 ), 0u );
	EXPECT_EQ( GetHeaviestBone( source, 0, 2 ), 1u );
	EXPECT_EQ( GetHeaviestBone( source, 0, 3 ), 2u );
	for( const std::vector<VertexWeight>& weights : source.meshes[0].geometry.weights )
	{
		float total = 0.0f;
		for( const VertexWeight& weight : weights )
		{
			total += weight.weight;
		}
		EXPECT_NEAR( total, 1.0f, 1e-5f );
		EXPECT_LE( weights.size(), 4u );
	}

	// Note: At rest, the skinned mesh is still where it was
	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	const std::vector<Vec3> rest = GetRestPositions( definition, data );
	ASSERT_EQ( rest.size(), data.positions.size() );
	for( u64 vertex = 0; vertex < rest.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( rest[vertex], data.positions[vertex], 1e-4f ) );
	}

	ModelSource noJoints = MakeThreeMeshes();
	EXPECT_FALSE( ModelOperations::SetAutomaticWeights( noJoints, 0 ) );
	EXPECT_FALSE( ModelOperations::SetAutomaticWeights( source, 5 ) );
}

TEST( ModelOperationsTests, AutomaticWeightsShadeOnlyNearTheJointsOfAThickLimb )
{
	// Note: A forearm as wide as it is long, from the elbow at 2 to the wrist at 4, which has no children
	ModelSource  source = MakeArm();
	PolygonMesh& arm    = source.meshes[0].geometry;
	arm.positions       = { Vec3( 1.5f, 2.0f, 0.0f ), Vec3( 1.5f, 3.0f, 0.0f ), Vec3( 1.5f, 4.0f, 0.0f ), Vec3( 1.5f, 4.5f, 0.0f ) };
	ASSERT_TRUE( ModelOperations::SetAutomaticWeights( source, 0, 0.25f ) );

	// Note: Half of the weight for each bone at the joints, all for the forearm in its middle, and all for the hand after the wrist
	EXPECT_NEAR( GetWeightOf( source, 0, 0, 0 ), 0.5f, 1e-5f );
	EXPECT_NEAR( GetWeightOf( source, 0, 0, 1 ), 0.5f, 1e-5f );
	EXPECT_NEAR( GetWeightOf( source, 0, 1, 1 ), 1.0f, 1e-5f );
	EXPECT_EQ( source.meshes[0].geometry.weights[1].size(), 1u );
	EXPECT_NEAR( GetWeightOf( source, 0, 2, 1 ), 0.5f, 1e-5f );
	EXPECT_NEAR( GetWeightOf( source, 0, 2, 2 ), 0.5f, 1e-5f );
	EXPECT_NEAR( GetWeightOf( source, 0, 3, 2 ), 1.0f, 1e-5f );

	// Note: Without blend, each vertex follows a single bone
	ASSERT_TRUE( ModelOperations::SetAutomaticWeights( source, 0, 0.0f ) );
	for( const std::vector<VertexWeight>& weights : source.meshes[0].geometry.weights )
	{
		EXPECT_EQ( weights.size(), 1u );
	}
}

TEST( ModelOperationsTests, AutomaticWeightsLeaveOutBonesThatDontDeform )
{
	ModelSource source             = MakeArm();
	source.bones[0].Editor_bDeform = false;
	ASSERT_TRUE( ModelOperations::SetAutomaticWeights( source, 0 ) );

	// Note: The elbow gets the whole weight, even next to the root
	EXPECT_NEAR( GetWeightOf( source, 0, 0, 1 ), 1.0f, 1e-5f );
	for( u32 position = 0; position < 4; ++position )
	{
		EXPECT_EQ( GetWeightOf( source, 0, position, 0 ), 0.0f );
	}
	for( const ModelSource::SkinBone& bone : source.meshes[0].skin.bones )
	{
		EXPECT_NE( bone.bone, 0u );
	}

	for( ModelSource::BoneDetails& details : source.bones )
	{
		details.Editor_bDeform = false;
	}
	EXPECT_FALSE( ModelOperations::SetAutomaticWeights( source, 0 ) );
}

TEST( ModelOperationsTests, ARigidlySkinnedMeshFollowsItsBoneExactly )
{
	ModelSource source = MakeArm();
	ASSERT_TRUE( ModelOperations::SetBoneWeight( source, 0, { 0, 1, 2, 3 }, 1, 1.0f ) );

	ModelDefinition beforeDefinition;
	ModelDrawData   before;
	source.Build( beforeDefinition, before );
	source.skeleton.bones[1].defaultTransform.position += Vec3( 0.0f, 0.0f, 3.0f );
	ModelDefinition afterDefinition;
	ModelDrawData   after;
	source.Build( afterDefinition, after );

	const std::vector<Vec3> rest  = GetRestPositions( beforeDefinition, before );
	const std::vector<Vec3> moved = GetRestPositions( afterDefinition, after );
	ASSERT_EQ( rest.size(), moved.size() );
	for( u64 vertex = 0; vertex < rest.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( moved[vertex], rest[vertex] + Vec3( 0.0f, 0.0f, 3.0f ), 1e-4f ) );
	}
}

TEST( ModelOperationsTests, SymmetrizingMirrorsSidedBonesAcrossX )
{
	ModelSource source = MakeArm();
	const u32   arm    = source.AddBone( "Arm.L", 1, ScaledTransform( Vec3( 1.0f, 0.5f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, -40.0f ) ), Vec3::V_One ), true );
	source.AddBone( "LeftHand", arm, ScaledTransform( Vec3( 0.0f, 1.0f, 0.5f ), Quat(), Vec3::V_One ), true );

	std::vector<u32> all( source.GetBoneCount() );
	for( u32 i = 0; i < all.size(); ++i )
	{
		all[i] = i;
	}
	EXPECT_EQ( ModelOperations::SymmetrizeBones( source, all ), 2u );

	// Note: The new arm hangs from the same spine, and the new hand from the new arm
	const u32 mirroredArm  = source.FindBone( "Arm.R" );
	const u32 mirroredHand = source.FindBone( "RightHand" );
	ASSERT_NE( mirroredArm, ModelSource::kNoIndex );
	ASSERT_NE( mirroredHand, ModelSource::kNoIndex );
	EXPECT_EQ( source.skeleton.bones[mirroredArm].parent, 1u );
	EXPECT_EQ( source.skeleton.bones[mirroredHand].parent, mirroredArm );
	EXPECT_TRUE( source.bones[mirroredHand].bJoint );

	const Matrix44 mirror = MakeScale( Vec3( -1.0f, 1.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( source.GetBoneMatrix( mirroredArm ), mirror * source.GetBoneMatrix( arm ) * mirror, 1e-5f ) );
	EXPECT_TRUE( IsClose( source.GetBoneMatrix( mirroredHand ), mirror * source.GetBoneMatrix( source.FindBone( "LeftHand" ) ) * mirror, 1e-5f ) );

	// Note: The second time, the bones of the other side are moved and not added. Bones without a side don't change
	const u64 count                                        = source.GetBoneCount();
	source.skeleton.bones[arm].defaultTransform.position.z = 2.0f;
	EXPECT_EQ( ModelOperations::SymmetrizeBones( source, { arm } ), 1u );
	EXPECT_EQ( source.GetBoneCount(), count );
	EXPECT_NEAR( source.GetBoneMatrix( mirroredArm ).col[3].z, 2.0f, 1e-5f );
	EXPECT_EQ( ModelOperations::SymmetrizeBones( source, { 0, 1 } ), 0u );
}

TEST( ModelOperationsTests, EdgesAreListedOnceAndNeverCrossAFace )
{
	const PolygonMesh              cube  = MakeCube();
	const std::vector<PolygonEdge> edges = ModelOperations::GetEdges( cube );
	ASSERT_EQ( edges.size(), 12u );

	std::set<PolygonEdge> unique;
	for( const PolygonEdge& edge : edges )
	{
		EXPECT_LT( edge.a, edge.b );
		EXPECT_FLOAT_EQ( ( cube.positions[edge.a] - cube.positions[edge.b] ).Length(), 2.0f );
		unique.insert( edge );
	}
	EXPECT_EQ( unique.size(), 12u );
}

TEST( ModelOperationsTests, SidesOfNoLengthAreNotEdges )
{
	PolygonMesh mesh;
	mesh.positions = { Vec3::V_Zero, Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	AddPolygon( mesh, { 0, 1, 1, 2 } );
	EXPECT_EQ( ModelOperations::GetEdges( mesh ).size(), 3u );
}

TEST( ModelOperationsTests, AModelHasTheEdgesOfItsMeshesAndTheJointsOfItsBones )
{
	ModelSource source;
	source.AddMesh( "First", MakeCube() );
	source.AddMesh( "Second", MakeCube() );
	EXPECT_EQ( ModelOperations::GetEdgeCount( source ), 24u );
	EXPECT_FALSE( ModelOperations::HasJoints( source ) );

	source.AddBone( "Joint", ModelSource::kNoIndex, ScaledTransform(), true );
	EXPECT_TRUE( ModelOperations::HasJoints( source ) );
}
