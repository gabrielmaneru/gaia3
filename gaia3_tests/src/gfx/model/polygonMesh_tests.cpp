#include "testHelpers.h"

#include <gfx/model/objFile.h>
#include <gfx/model/polygonMesh.h>

#include <algorithm>
#include <set>
#include <string>
#include <vector>

namespace
{
// Note: The whole asset, and its first geometry, which is all most of these files have
struct ImportResult
{
	bool        bImported = false;
	ModelAsset  asset;
	PolygonMesh mesh;
};

ImportResult ImportObjText( const std::string& text )
{
	ScopedTempDir directory;

	ImportResult result;
	result.bImported = ObjFile::Import( directory.Write( "mesh.obj", text ), result.asset );
	if( !result.asset.geometries.empty() )
	{
		result.mesh = result.asset.geometries[0];
	}
	return result;
}

std::vector<std::string> GetNodeNames( const ModelAsset& asset )
{
	std::vector<std::string> names;
	for( const ModelNode& node : asset.nodes )
	{
		names.push_back( node.name );
	}
	return names;
}

// Note: A unit cube made of quads, with one normal per face, as modelling tools write it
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

// Note: A six-sided cylinder: each cap is one hexagon and the side is six quads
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

std::vector<u32> GetCornerPositions( const PolygonMesh& mesh, u64 polygonIndex )
{
	std::vector<u32> positions;
	const Polygon&   polygon = mesh.polygons[polygonIndex];
	for( u32 i = 0; i < polygon.cornerCount; ++i )
	{
		positions.push_back( mesh.corners[polygon.firstCorner + i].position );
	}
	return positions;
}
} // namespace

TEST( PolygonMeshTests, ACubeKeepsItsEightCornersAndSixQuads )
{
	const ImportResult result = ImportObjText( kQuadCube );
	ASSERT_TRUE( result.bImported );

	// Note: Shared as in the file, so moving a corner moves it for all three faces that touch it
	EXPECT_EQ( result.mesh.positions.size(), 8u );
	ASSERT_EQ( result.mesh.polygons.size(), 6u );
	for( const Polygon& polygon : result.mesh.polygons )
	{
		EXPECT_EQ( polygon.cornerCount, 4u );
	}
	EXPECT_EQ( GetCornerPositions( result.mesh, 0 ), ( std::vector<u32>{ 0, 3, 2, 1 } ) );
	EXPECT_EQ( GetNodeNames( result.asset ), ( std::vector<std::string>{ "Cube" } ) );
}

TEST( PolygonMeshTests, ACubeHasTwelveEdges )
{
	const ImportResult result = ImportObjText( kQuadCube );
	ASSERT_TRUE( result.bImported );

	const std::vector<PolygonEdge> edges = result.mesh.GetEdges();
	ASSERT_EQ( edges.size(), 12u );

	// Note: Lower index first, and no diagonal of a face is an edge
	std::set<std::pair<u32, u32>> unique;
	for( const PolygonEdge& edge : edges )
	{
		EXPECT_LT( edge.a, edge.b );
		unique.insert( { edge.a, edge.b } );
	}
	EXPECT_EQ( unique.size(), 12u );
	EXPECT_EQ( unique.count( { 0, 2 } ), 0u );
}

TEST( PolygonMeshTests, ACylinderCapIsOnePolygon )
{
	const ImportResult result = ImportObjText( kHexagonalPrism );
	ASSERT_TRUE( result.bImported );

	ASSERT_EQ( result.mesh.polygons.size(), 8u );
	EXPECT_EQ( result.mesh.polygons[0].cornerCount, 6u );
	EXPECT_EQ( result.mesh.polygons[1].cornerCount, 6u );
	EXPECT_EQ( result.mesh.GetEdges().size(), 18u );

	// Note: Two hexagons of four triangles each, and six quads of two
	EXPECT_EQ( result.mesh.GetTriangleCount(), 20u );
}

TEST( PolygonMeshTests, PolygonsAreCutIntoAFanFromTheirFirstCorner )
{
	const ImportResult result = ImportObjText( "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n" );
	ASSERT_TRUE( result.bImported );

	ModelData data;
	result.mesh.BuildModelData( data );

	EXPECT_EQ( data.indices, ( std::vector<u32>{ 0, 1, 2, 0, 2, 3 } ) );
	EXPECT_EQ( data.positions.size(), 4u );
}

TEST( PolygonMeshTests, LookupsLeadBackToPolygonsAndPositions )
{
	const ImportResult result = ImportObjText( kHexagonalPrism );
	ASSERT_TRUE( result.bImported );

	ModelData          data;
	PolygonMeshLookups lookups;
	result.mesh.BuildModelData( data, &lookups );

	ASSERT_EQ( lookups.triangleToPolygon.size(), data.GetTriangleCount() );
	ASSERT_EQ( lookups.vertexToPosition.size(), data.positions.size() );

	// Note: The first cap's four triangles all lead to it
	EXPECT_EQ( std::count( lookups.triangleToPolygon.begin(), lookups.triangleToPolygon.end(), 0u ), 4 );
	EXPECT_EQ( lookups.triangleToPolygon[0], 0u );

	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		EXPECT_TRUE( data.positions[vertex] == result.mesh.positions[lookups.vertexToPosition[vertex]] );
	}
}

TEST( PolygonMeshTests, CornersWithDifferentNormalsSplitIntoVertices )
{
	const ImportResult result = ImportObjText( kQuadCube );
	ASSERT_TRUE( result.bImported );

	ModelData          data;
	PolygonMeshLookups lookups;
	result.mesh.BuildModelData( data, &lookups );

	// Note: Each of the 8 positions meets three faces with their own normal, so drawing needs 24 vertices
	EXPECT_EQ( data.positions.size(), 24u );
	EXPECT_EQ( data.GetTriangleCount(), 12u );
	EXPECT_EQ( std::count( lookups.vertexToPosition.begin(), lookups.vertexToPosition.end(), 0u ), 3 );
}

TEST( PolygonMeshTests, CornersCanLeaveOutUVsAndNormals )
{
	const ImportResult result = ImportObjText( "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.5 0.5\nf 1/1 2 3\n" );
	ASSERT_TRUE( result.bImported );

	ASSERT_EQ( result.mesh.corners.size(), 3u );
	EXPECT_EQ( result.mesh.corners[0].uv, 0u );
	EXPECT_EQ( result.mesh.corners[0].normal, PolygonCorner::kNoIndex );
	EXPECT_EQ( result.mesh.corners[1].uv, PolygonCorner::kNoIndex );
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

	// Note: The third face is back in the first object, so it joins the first node's geometry
	EXPECT_EQ( GetNodeNames( result.asset ), ( std::vector<std::string>{ "first", "second" } ) );
	ASSERT_EQ( result.asset.geometries.size(), 2u );
	ASSERT_EQ( result.asset.geometries[0].polygons.size(), 3u );
	EXPECT_EQ( result.asset.geometries[0].polygons[1].materialSlot, "wood" );
	EXPECT_EQ( result.asset.geometries[1].polygons.size(), 1u );

	ModelData data;
	result.asset.BuildModelData( data );

	// Note: The first mesh draws stone before wood, the order they first appear in it
	ASSERT_EQ( data.meshes.size(), 2u );
	ASSERT_EQ( data.meshes[0].subMeshes.size(), 2u );
	EXPECT_EQ( data.meshes[0].subMeshes[0].materialSlot, "stone" );
	EXPECT_EQ( data.meshes[0].subMeshes[0].indexCount, 6u );
	EXPECT_EQ( data.meshes[0].subMeshes[1].materialSlot, "wood" );
	EXPECT_EQ( data.meshes[1].subMeshes[0].materialSlot, "stone" );
}

TEST( PolygonMeshTests, SidesOfNoLengthAreNotEdges )
{
	const ImportResult result = ImportObjText( "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 2 3\n" );
	ASSERT_TRUE( result.bImported );

	EXPECT_EQ( result.mesh.GetEdges().size(), 3u );
}

TEST( PolygonMeshTests, TheEngineModelsBuildAsBefore )
{
	// Note: The counts the importer gave before it went through polygons
	struct Expected
	{
		const char* name;
		u64         vertices;
		u64         indices;
	};
	constexpr Expected kModels[] = {
	    { "cube", 24, 36 }, { "dodecahedron", 60, 108 }, { "icosahedron", 60, 60 }, { "octahedron", 24, 24 },
	    { "plane", 4, 6 },  { "quad", 4, 6 },            { "tetrahedron", 12, 12 }, { "triangle", 3, 3 },
	};

	for( const Expected& model : kModels )
	{
		ModelData data;
		ASSERT_TRUE( ObjFile::Import( std::string( GAIA3_ASSETS_PATH "models/" ) + model.name + ".obj", data ) ) << model.name;
		EXPECT_EQ( data.positions.size(), model.vertices ) << model.name;
		EXPECT_EQ( data.indices.size(), model.indices ) << model.name;
	}
}
