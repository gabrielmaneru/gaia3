#include "testHelpers.h"

#include <core/model/formats/objFile.h>
#include <core/model/polygonMesh.h>

#include <algorithm>
#include <string>
#include <vector>

namespace
{
struct ImportResult
{
	bool        bImported = false;
	ModelSource source;
	PolygonMesh mesh;
};

ImportResult ImportObjText( const std::string& text )
{
	ScopedTempDir directory;

	ImportResult result;
	result.bImported = ObjFile::Import( directory.Write( "testMesh.obj", text ), result.source );
	if( !result.source.meshes.empty() )
	{
		result.mesh = result.source.meshes[0].geometry;
	}
	return result;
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

const char* const kQuadCube = R"(o Cube
v -1 -1 -1
v 1 -1 -1
v 1 1 -1
v -1 1 -1
v -1 -1 1
v 1 -1 1
v 1 1 1
v -1 1 1
vn 0 0 -1
vn 0 0 1
vn -1 0 0
vn 1 0 0
vn 0 -1 0
vn 0 1 0
f 1//1 4//1 3//1 2//1
f 5//2 6//2 7//2 8//2
f 1//3 5//3 8//3 4//3
f 2//4 3//4 7//4 6//4
f 1//5 2//5 6//5 5//5
f 4//6 8//6 7//6 3//6
)";

const char* const kHexagonalPrism = R"(o Cylinder
v 1 0 0
v 0.5 0 0.866
v -0.5 0 0.866
v -1 0 0
v -0.5 0 -0.866
v 0.5 0 -0.866
v 1 1 0
v 0.5 1 0.866
v -0.5 1 0.866
v -1 1 0
v -0.5 1 -0.866
v 0.5 1 -0.866
f 7 12 11 10 9 8
f 1 2 3 4 5 6
f 1 7 8 2
f 2 8 9 3
f 3 9 10 4
f 4 10 11 5
f 5 11 12 6
f 6 12 7 1
)";

std::vector<u32> GetVertexPositions( const PolygonMesh& mesh, u64 polygonIndex )
{
	std::vector<u32> positions;
	const Polygon&   polygon = mesh.polygons[polygonIndex];
	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		positions.push_back( mesh.vertices[polygon.firstVertex + i].position );
	}
	return positions;
}
} // namespace

TEST( PolygonMeshTests, ACubeKeepsItsEightVerticesAndSixQuads )
{
	const ImportResult result = ImportObjText( kQuadCube );
	ASSERT_TRUE( result.bImported );

	// Note: The positions are shared like in the file, so moving one moves it in its three faces
	EXPECT_EQ( result.mesh.positions.size(), 8u );
	ASSERT_EQ( result.mesh.polygons.size(), 6u );
	for( const Polygon& polygon : result.mesh.polygons )
	{
		EXPECT_EQ( polygon.vertexCount, 4u );
	}
	EXPECT_EQ( GetVertexPositions( result.mesh, 0 ), ( std::vector<u32>{ 0, 3, 2, 1 } ) );
	EXPECT_EQ( GetMeshNames( result.source ), ( std::vector<std::string>{ "Cube" } ) );
}

TEST( PolygonMeshTests, ACylinderCapIsOnePolygon )
{
	const ImportResult result = ImportObjText( kHexagonalPrism );
	ASSERT_TRUE( result.bImported );

	ASSERT_EQ( result.mesh.polygons.size(), 8u );
	EXPECT_EQ( result.mesh.polygons[0].vertexCount, 6u );
	EXPECT_EQ( result.mesh.polygons[1].vertexCount, 6u );

	// Note: Two hexagons with four triangles each, and six quads with two
	ModelDrawData data;
	result.mesh.BuildDrawData( data );
	EXPECT_EQ( data.GetTriangleCount(), 20u );
}

TEST( PolygonMeshTests, PolygonsAreCutIntoAFanFromTheirFirstVertex )
{
	const ImportResult result = ImportObjText( "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n" );
	ASSERT_TRUE( result.bImported );

	ModelDrawData data;
	result.mesh.BuildDrawData( data );

	EXPECT_EQ( data.indices, ( std::vector<u32>{ 0, 1, 2, 0, 2, 3 } ) );
	EXPECT_EQ( data.positions.size(), 4u );
}

TEST( PolygonMeshTests, LookupsLeadBackToPolygonsAndPositions )
{
	const ImportResult result = ImportObjText( kHexagonalPrism );
	ASSERT_TRUE( result.bImported );

	ModelDrawData      data;
	PolygonMeshLookups lookups;
	result.mesh.BuildDrawData( data, &lookups );

	ASSERT_EQ( lookups.triangleToPolygon.size(), data.GetTriangleCount() );
	ASSERT_EQ( lookups.vertexToPosition.size(), data.positions.size() );

	EXPECT_EQ( std::count( lookups.triangleToPolygon.begin(), lookups.triangleToPolygon.end(), 0u ), 4 );
	EXPECT_EQ( lookups.triangleToPolygon[0], 0u );

	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		EXPECT_TRUE( data.positions[vertex] == result.mesh.positions[lookups.vertexToPosition[vertex]] );
	}
}

TEST( PolygonMeshTests, VerticesWithDifferentNormalsSplitIntoVertices )
{
	const ImportResult result = ImportObjText( kQuadCube );
	ASSERT_TRUE( result.bImported );

	ModelDrawData      data;
	PolygonMeshLookups lookups;
	result.mesh.BuildDrawData( data, &lookups );

	// Note: Three faces share each of the 8 positions, and each face has its own normal
	EXPECT_EQ( data.positions.size(), 24u );
	EXPECT_EQ( data.GetTriangleCount(), 12u );
	EXPECT_EQ( std::count( lookups.vertexToPosition.begin(), lookups.vertexToPosition.end(), 0u ), 3 );
}

TEST( PolygonMeshTests, VerticesCanLeaveOutUVsAndNormals )
{
	const ImportResult result = ImportObjText( "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.5 0.5\nf 1/1 2 3\n" );
	ASSERT_TRUE( result.bImported );

	ASSERT_EQ( result.mesh.vertices.size(), 3u );
	EXPECT_EQ( result.mesh.vertices[0].uv, 0u );
	EXPECT_EQ( result.mesh.vertices[0].normal, PolygonVertex::kNoIndex );
	EXPECT_EQ( result.mesh.vertices[1].uv, PolygonVertex::kNoIndex );
}

TEST( PolygonMeshTests, MaterialsAndRepeatedObjectNamesGroupLikeTheImporter )
{
	const ImportResult result = ImportObjText( R"(v 0 0 0
v 1 0 0
v 0 1 0
o first
usemtl stone
f 1 2 3
o second
f 1 2 3
o first
usemtl wood
f 1 2 3
usemtl stone
f 1 2 3
)" );
	ASSERT_TRUE( result.bImported );

	EXPECT_EQ( GetMeshNames( result.source ), ( std::vector<std::string>{ "first", "second" } ) );
	ASSERT_EQ( result.source.meshes.size(), 2u );
	ASSERT_EQ( result.source.meshes[0].geometry.polygons.size(), 3u );
	EXPECT_EQ( result.source.meshes[0].geometry.polygons[1].materialSlot, "wood" );
	EXPECT_EQ( result.source.meshes[1].geometry.polygons.size(), 1u );

	ModelDefinition definition;
	ModelDrawData   data;
	result.source.Build( definition, data );

	ASSERT_EQ( data.meshes.size(), 2u );
	ASSERT_EQ( data.meshes[0].subMeshes.size(), 2u );
	EXPECT_EQ( data.meshes[0].subMeshes[0].materialSlot, "stone" );
	EXPECT_EQ( data.meshes[0].subMeshes[0].indexCount, 6u );
	EXPECT_EQ( data.meshes[0].subMeshes[1].materialSlot, "wood" );
	EXPECT_EQ( data.meshes[1].subMeshes[0].materialSlot, "stone" );
}

TEST( PolygonMeshTests, TheEngineModelsBuildAsBefore )
{
	struct Expected
	{
		const char* name;
		u64         vertices;
		u64         indices;
	};
	constexpr Expected kModels[] = {
	    { "cube", 24, 36 },
	    { "dodecahedron", 60, 108 },
	    { "icosahedron", 60, 60 },
	    { "octahedron", 24, 24 },
	    { "plane", 4, 6 },
	    { "quad", 4, 6 },
	    { "tetrahedron", 12, 12 },
	    { "triangle", 3, 3 },
	};

	for( const Expected& model : kModels )
	{
		ModelDefinition definition;
		ModelDrawData   data;
		ASSERT_TRUE( ObjFile::Import( std::string( GAIA3_ASSETS_PATH "models/" ) + model.name + ".obj", definition, data ) ) << model.name;
		EXPECT_EQ( data.positions.size(), model.vertices ) << model.name;
		EXPECT_EQ( data.indices.size(), model.indices ) << model.name;
	}
}
