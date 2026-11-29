#include "testHelpers.h"

#include <gfx/model/objFile.h>
#include <gfx/model/polygonMesh.h>
#include <math/vectorTransforms.h>

#include <algorithm>
#include <fstream>
#include <sstream>
#include <string>

namespace
{
struct ImportResult
{
	bool      bImported = false;
	ModelData data;
};

ImportResult ImportObjText( const std::string& text )
{
	ScopedTempDir directory;

	ImportResult result;
	result.bImported = ObjFile::Import( directory.Write( "mesh.obj", text ), result.data );
	return result;
}

const char* const kTriangle = "v 0 0 0\nv 1 0 0\nv 0 1 0\n";
} // namespace

TEST( ObjFileImportTests, MissingFileFails )
{
	ModelData data;

	EXPECT_FALSE( ObjFile::Import( "this/file/does/not/exist.obj", data ) );
}

TEST( ObjFileImportTests, LoadsTriangleWithAllAttributes )
{
	const ImportResult result = ImportObjText( R"(# comment
o triangle
mtllib unused.mtl
v 1 2 3
v 4 5 6
v 7 8 9
vt 0.25 0.75
vt 0.5
vn 0 0 1
usemtl unused
s off
f 1/1/1 2/2/1 3/1/1
)" );

	ASSERT_TRUE( result.bImported );
	const ModelData& data = result.data;

	ASSERT_EQ( data.positions.size(), 3u );
	ASSERT_EQ( data.normals.size(), 3u );
	ASSERT_EQ( data.uvs.size(), 3u );
	EXPECT_EQ( data.indices, ( std::vector<u32>{ 0, 1, 2 } ) );

	EXPECT_TRUE( data.positions[1] == Vec3( 4.0f, 5.0f, 6.0f ) );
	EXPECT_TRUE( data.normals[2] == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( data.uvs[0] == Vec2( 0.25f, 0.75f ) );
	EXPECT_TRUE( data.uvs[1] == Vec2( 0.5f, 0.0f ) );
}

TEST( ObjFileImportTests, TriangulatesPolygonsAndSharesVertices )
{
	const ImportResult result = ImportObjText( "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n" );

	ASSERT_TRUE( result.bImported );
	EXPECT_EQ( result.data.positions.size(), 4u );
	EXPECT_EQ( result.data.indices, ( std::vector<u32>{ 0, 1, 2, 0, 2, 3 } ) );
}

TEST( ObjFileImportTests, SplitsVerticesWithDifferentAttributes )
{
	const ImportResult result = ImportObjText( "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nvn 0 0 -1\n"
	                                           "f 1//1 2//1 3//1\nf 1//2 3//2 2//2\n" );

	ASSERT_TRUE( result.bImported );
	EXPECT_EQ( result.data.positions.size(), 6u );
	EXPECT_EQ( result.data.normals.size(), 6u );
	EXPECT_EQ( result.data.indices.size(), 6u );
}

TEST( ObjFileImportTests, MissingAttributesDefaultToZero )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "f 1 2 3\n" );

	ASSERT_TRUE( result.bImported );
	ASSERT_EQ( result.data.normals.size(), 3u );
	ASSERT_EQ( result.data.uvs.size(), 3u );
	EXPECT_TRUE( result.data.normals[0] == Vec3::V_Zero );
	EXPECT_TRUE( result.data.uvs[0] == Vec2::V_Zero );
}

TEST( ObjFileImportTests, HandlesWindowsLineEndings )
{
	const ImportResult result = ImportObjText( "v 0 0 0\r\nv 1 0 0\r\nv 0 1 0\r\nusemtl stone\r\nf 1 2 3\r\n" );

	ASSERT_TRUE( result.bImported );
	EXPECT_EQ( result.data.indices.size(), 3u );
	ASSERT_EQ( result.data.meshes[0].subMeshes.size(), 1u );
	EXPECT_EQ( result.data.meshes[0].subMeshes[0].materialSlot, "stone" );
}

TEST( ObjFileImportTests, RejectsMalformedData )
{
	EXPECT_FALSE( ImportObjText( "" ).bImported );
	EXPECT_FALSE( ImportObjText( kTriangle ).bImported );
	EXPECT_FALSE( ImportObjText( "v 0 0\n" ).bImported );
	EXPECT_FALSE( ImportObjText( std::string( kTriangle ) + "f 1 2\n" ).bImported );
	EXPECT_FALSE( ImportObjText( std::string( kTriangle ) + "f 1 2 4\n" ).bImported );
	EXPECT_FALSE( ImportObjText( std::string( kTriangle ) + "f 0 1 2\n" ).bImported );
	EXPECT_FALSE( ImportObjText( std::string( kTriangle ) + "f 1 2 x\n" ).bImported );
	EXPECT_FALSE( ImportObjText( std::string( kTriangle ) + "f 1/9 2 3\n" ).bImported );
}

TEST( ObjFileImportTests, RejectsNegativeIndices )
{
	EXPECT_FALSE( ImportObjText( std::string( kTriangle ) + "f -3 -2 -1\n" ).bImported );
}

TEST( ObjFileImportTests, FacesWithoutAMaterialFormOneSubMesh )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "f 1 2 3\nf 3 2 1\n" );

	ASSERT_TRUE( result.bImported );
	ASSERT_EQ( result.data.meshes[0].subMeshes.size(), 1u );

	const SubMeshData& subMesh = result.data.meshes[0].subMeshes[0];
	EXPECT_EQ( subMesh.materialSlot, "" );
	EXPECT_EQ( subMesh.indexOffset, 0u );
	EXPECT_EQ( subMesh.indexCount, 6u );
}

TEST( ObjFileImportTests, FacesAreGroupedByMaterialInTheOrderTheyAppear )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "usemtl bricks\nf 1 2 3\n"
	                                                                      "usemtl fabric\nf 3 2 1\n"
	                                                                      "usemtl bricks\nf 2 3 1\n" );

	ASSERT_TRUE( result.bImported );
	ASSERT_EQ( result.data.meshes[0].subMeshes.size(), 2u );

	const SubMeshData& bricks = result.data.meshes[0].subMeshes[0];
	EXPECT_EQ( bricks.materialSlot, "bricks" );
	EXPECT_EQ( bricks.indexOffset, 0u );
	EXPECT_EQ( bricks.indexCount, 6u );

	const SubMeshData& fabric = result.data.meshes[0].subMeshes[1];
	EXPECT_EQ( fabric.materialSlot, "fabric" );
	EXPECT_EQ( fabric.indexOffset, 6u );
	EXPECT_EQ( fabric.indexCount, 3u );

	EXPECT_EQ( result.data.indices.size(), 9u );
}

TEST( ObjFileImportTests, SubMeshesShareTheVertices )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "usemtl bricks\nf 1 2 3\nusemtl fabric\nf 1 2 3\n" );

	ASSERT_TRUE( result.bImported );
	EXPECT_EQ( result.data.positions.size(), 3u );
	EXPECT_EQ( result.data.indices, ( std::vector<u32>{ 0, 1, 2, 0, 1, 2 } ) );
}

TEST( ObjFileImportTests, FacesBeforeTheFirstMaterialUseTheDefaultSlot )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "f 1 2 3\nusemtl bricks\nf 3 2 1\nusemtl\nf 2 3 1\n" );

	ASSERT_TRUE( result.bImported );
	ASSERT_EQ( result.data.meshes[0].subMeshes.size(), 2u );
	EXPECT_EQ( result.data.meshes[0].subMeshes[0].materialSlot, "" );
	EXPECT_EQ( result.data.meshes[0].subMeshes[0].indexCount, 6u );
	EXPECT_EQ( result.data.meshes[0].subMeshes[1].materialSlot, "bricks" );
}

TEST( ObjFileImportTests, MaterialsWithoutFacesAddNoSubMesh )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "usemtl unused\nusemtl bricks\nf 1 2 3\n" );

	ASSERT_TRUE( result.bImported );
	ASSERT_EQ( result.data.meshes[0].subMeshes.size(), 1u );
	EXPECT_EQ( result.data.meshes[0].subMeshes[0].materialSlot, "bricks" );
}

TEST( ObjFileImportTests, FacesWithoutAnObjectFormOneUnnamedMesh )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "f 1 2 3\n" );

	ASSERT_TRUE( result.bImported );
	ASSERT_EQ( result.data.meshes.size(), 1u );
	EXPECT_EQ( result.data.meshes[0].name, "" );
}

TEST( ObjFileImportTests, ObjectsAndGroupsBecomeMeshes )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "o column\nusemtl stone\nf 1 2 3\n"
	                                                                      "g curtain\nusemtl fabric\nf 3 2 1\nusemtl stone\nf 2 3 1\n" );

	ASSERT_TRUE( result.bImported );
	ASSERT_EQ( result.data.meshes.size(), 2u );

	const MeshData& column = result.data.meshes[0];
	EXPECT_EQ( column.name, "column" );
	ASSERT_EQ( column.subMeshes.size(), 1u );
	EXPECT_EQ( column.subMeshes[0].materialSlot, "stone" );
	EXPECT_EQ( column.subMeshes[0].indexOffset, 0u );

	const MeshData& curtain = result.data.meshes[1];
	EXPECT_EQ( curtain.name, "curtain" );
	ASSERT_EQ( curtain.subMeshes.size(), 2u );
	EXPECT_EQ( curtain.subMeshes[0].materialSlot, "fabric" );
	EXPECT_EQ( curtain.subMeshes[0].indexOffset, 3u );
	EXPECT_EQ( curtain.subMeshes[1].materialSlot, "stone" );
	EXPECT_EQ( curtain.subMeshes[1].indexOffset, 6u );
}

TEST( ObjFileImportTests, RepeatedObjectNamesJoinTheEarlierMesh )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "o a\nf 1 2 3\no b\nf 3 2 1\no a\nf 2 3 1\n" );

	ASSERT_TRUE( result.bImported );
	ASSERT_EQ( result.data.meshes.size(), 2u );
	EXPECT_EQ( result.data.meshes[0].name, "a" );
	EXPECT_EQ( result.data.meshes[0].subMeshes[0].indexCount, 6u );
	EXPECT_EQ( result.data.meshes[1].subMeshes[0].indexCount, 3u );
}

TEST( ObjFileImportTests, ObjectsWithoutFacesAddNoMesh )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "o empty\ng body\nf 1 2 3\n" );

	ASSERT_TRUE( result.bImported );
	ASSERT_EQ( result.data.meshes.size(), 1u );
	EXPECT_EQ( result.data.meshes[0].name, "body" );
}

TEST( ObjFileImportTests, NamesKeepTheirSpaces )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "g wall left \r\nf 1 2 3\n" );

	ASSERT_TRUE( result.bImported );
	EXPECT_EQ( result.data.meshes[0].name, "wall left" );
}

TEST( ObjFileImportTests, MaterialLibrariesAreKept )
{
	const ImportResult result = ImportObjText( "mtllib sponza.mtl extra.mtl\nmtllib more.mtl\n" + std::string( kTriangle ) + "f 1 2 3\n" );

	ASSERT_TRUE( result.bImported );
	EXPECT_EQ( result.data.materialLibraries, ( std::vector<std::string>{ "sponza.mtl", "extra.mtl", "more.mtl" } ) );
}

TEST( ObjFileImportTests, EachObjectHasVerticesOfItsOwn )
{
	// Note: Both objects use the same three file positions, each becomes a node with its own copy of them
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "o a\nf 1 2 3\no b\nf 1 2 3\n" );

	ASSERT_TRUE( result.bImported );
	EXPECT_EQ( result.data.positions.size(), 6u );
	EXPECT_EQ( result.data.indices.size(), 6u );
}

TEST( ObjFileImportTests, ObjectsBecomeRootNodesWithTheirOwnGeometry )
{
	// Note: Only the positions an object uses come with it, in file order
	ScopedTempDir     directory;
	const std::string path = directory.Write( "objects.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 5 5 5\nv 6 5 5\no a\nf 1 2 3\no b\nf 2 5 4\n" );

	ModelAsset asset;
	ASSERT_TRUE( ObjFile::Import( path, asset ) );

	ASSERT_EQ( asset.nodes.size(), 2u );
	EXPECT_EQ( asset.nodes[1].name, "b" );
	EXPECT_EQ( asset.nodes[1].parent, ModelNode::kNoIndex );
	ASSERT_EQ( asset.geometries.size(), 2u );
	ASSERT_EQ( asset.geometries[1].positions.size(), 3u );
	EXPECT_TRUE( asset.geometries[1].positions[0] == Vec3( 1.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( asset.geometries[1].positions[2] == Vec3( 6.0f, 5.0f, 5.0f ) );
	EXPECT_EQ( asset.geometries[1].corners[1].position, 2u );
}

TEST( ObjFileImportTests, ImportingAgainReplacesThePreviousData )
{
	ScopedTempDir     directory;
	const std::string path = directory.Write( "mesh.obj", std::string( kTriangle ) + "f 1 2 3\n" );

	ModelData data;
	ASSERT_TRUE( ObjFile::Import( path, data ) );
	ASSERT_TRUE( ObjFile::Import( path, data ) );

	EXPECT_EQ( data.positions.size(), 3u );
	EXPECT_EQ( data.meshes[0].subMeshes.size(), 1u );
}

TEST( ObjFileImportTests, TheEngineCubeHasUVs )
{
	ModelData data;
	ASSERT_TRUE( ObjFile::Import( GAIA3_ASSETS_PATH "models/cube.obj", data ) );

	EXPECT_EQ( data.indices.size(), 36u );
	ASSERT_EQ( data.meshes[0].subMeshes.size(), 1u );

	bool bHasUVs = false;
	for( const Vec2& uv : data.uvs )
	{
		bHasUVs = bHasUVs || uv.x != 0.0f || uv.y != 0.0f;
	}
	EXPECT_TRUE( bHasUVs );
}

// Note: Writing, and reading back what was written
namespace
{
void ExpectSameMesh( const PolygonMesh& actual, const PolygonMesh& expected )
{
	ASSERT_EQ( actual.positions.size(), expected.positions.size() );
	for( u64 i = 0; i < expected.positions.size(); ++i )
	{
		EXPECT_TRUE( actual.positions[i] == expected.positions[i] ) << "position " << i;
	}

	ASSERT_EQ( actual.uvs.size(), expected.uvs.size() );
	for( u64 i = 0; i < expected.uvs.size(); ++i )
	{
		EXPECT_TRUE( actual.uvs[i] == expected.uvs[i] ) << "uv " << i;
	}

	ASSERT_EQ( actual.normals.size(), expected.normals.size() );
	for( u64 i = 0; i < expected.normals.size(); ++i )
	{
		EXPECT_TRUE( actual.normals[i] == expected.normals[i] ) << "normal " << i;
	}

	ASSERT_EQ( actual.corners.size(), expected.corners.size() );
	for( u64 i = 0; i < expected.corners.size(); ++i )
	{
		EXPECT_EQ( actual.corners[i].position, expected.corners[i].position ) << "corner " << i;
		EXPECT_EQ( actual.corners[i].uv, expected.corners[i].uv ) << "corner " << i;
		EXPECT_EQ( actual.corners[i].normal, expected.corners[i].normal ) << "corner " << i;
	}

	ASSERT_EQ( actual.polygons.size(), expected.polygons.size() );
	for( u64 i = 0; i < expected.polygons.size(); ++i )
	{
		EXPECT_EQ( actual.polygons[i].firstCorner, expected.polygons[i].firstCorner ) << "polygon " << i;
		EXPECT_EQ( actual.polygons[i].cornerCount, expected.polygons[i].cornerCount ) << "polygon " << i;
		EXPECT_EQ( actual.polygons[i].materialSlot, expected.polygons[i].materialSlot ) << "polygon " << i;
	}
}

void ExpectSameAsset( const ModelAsset& actual, const ModelAsset& expected )
{
	ASSERT_EQ( actual.nodes.size(), expected.nodes.size() );
	for( u64 i = 0; i < expected.nodes.size(); ++i )
	{
		EXPECT_EQ( actual.nodes[i].name, expected.nodes[i].name ) << "node " << i;
		EXPECT_EQ( actual.nodes[i].parent, expected.nodes[i].parent ) << "node " << i;
		EXPECT_EQ( actual.nodes[i].geometry, expected.nodes[i].geometry ) << "node " << i;
	}

	ASSERT_EQ( actual.geometries.size(), expected.geometries.size() );
	for( u64 i = 0; i < expected.geometries.size(); ++i )
	{
		SCOPED_TRACE( "geometry " + std::to_string( i ) );
		ExpectSameMesh( actual.geometries[i], expected.geometries[i] );
	}

	EXPECT_EQ( actual.materialLibraries, expected.materialLibraries );
}

std::string ReadText( const std::string& path )
{
	std::ifstream     file( path );
	std::stringstream text;
	text << file.rdbuf();
	return text.str();
}

ModelAsset RoundTrip( const ModelAsset& asset, const ScopedTempDir& directory )
{
	const std::string path = directory.PathTo( "saved.obj" );
	EXPECT_TRUE( ObjFile::Export( path, asset ) );

	ModelAsset loaded;
	EXPECT_TRUE( ObjFile::Import( path, loaded ) );
	return loaded;
}

// Note: One root node drawing a geometry of the given corners over three positions
ModelAsset MakeSingleNode( const std::string& name, std::vector<PolygonCorner> corners, std::vector<Polygon> polygons )
{
	PolygonMesh geometry;
	geometry.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	geometry.corners   = std::move( corners );
	geometry.polygons  = std::move( polygons );

	ModelAsset asset;
	asset.AddNode( name, geometry );
	return asset;
}
} // namespace

TEST( ObjFileExportTests, AModelWithEverythingComesBackTheSame )
{
	ScopedTempDir     directory;
	const std::string source = directory.Write( "source.obj", R"(mtllib bricks.mtl extra.mtl
v 0.1 0.2 0.3
v 1 0 0
v 1 1 0
v 0 1 0
v -3.14159 2.71828 1e-7
vt 0 0
vt 1 0.333333
vt 0.5 1
vn 0 0 1
vn 0 0.707107 0.707107
o wall left
usemtl stone
f 1/1/1 2/2/1 3/3/1 4/1/1
usemtl wood
f 2/2/2 5/3/2 3/1/2
o floor
f 1 2 5
usemtl
f 1//1 3//1 4//1
)" );

	ModelAsset original;
	ASSERT_TRUE( ObjFile::Import( source, original ) );

	ExpectSameAsset( RoundTrip( original, directory ), original );
}

TEST( ObjFileExportTests, CornersOnlyWriteWhatTheyHave )
{
	ModelAsset   asset    = MakeSingleNode( "corners", { PolygonCorner{ 0 }, PolygonCorner{ 1, 0 }, PolygonCorner{ 2, PolygonCorner::kNoIndex, 0 } }, { Polygon{ 0, 3, "" } } );
	PolygonMesh& geometry = asset.geometries[0];
	geometry.uvs          = { Vec2( 0.5f, 0.5f ) };
	geometry.normals      = { Vec3( 0.0f, 0.0f, 1.0f ) };

	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "corners.obj" );
	ASSERT_TRUE( ObjFile::Export( path, asset ) );

	EXPECT_NE( ReadText( path ).find( "f 1 2/1 3//1\n" ), std::string::npos );
	ExpectSameAsset( RoundTrip( asset, directory ), asset );
}

TEST( ObjFileExportTests, NumbersComeBackExactly )
{
	// Note: Values with no short decimal form, which a fixed number of digits would round
	ModelAsset asset              = MakeSingleNode( "numbers", { PolygonCorner{ 0 }, PolygonCorner{ 1 }, PolygonCorner{ 2 } }, { Polygon{ 0, 3, "" } } );
	asset.geometries[0].positions = { Vec3( 0.1f, 1.0f / 3.0f, 123456.789f ), Vec3( -1e-8f, 3.4e38f, 0.0f ), Vec3( 2.0f / 3.0f, -0.0f, 7.0f ) };

	ScopedTempDir directory;
	ExpectSameAsset( RoundTrip( asset, directory ), asset );
}

TEST( ObjFileExportTests, MaterialsAreOnlyNamedWhenTheyChange )
{
	const std::vector<PolygonCorner> triangle = { PolygonCorner{ 0 }, PolygonCorner{ 1 }, PolygonCorner{ 2 } };
	std::vector<PolygonCorner>       twice    = triangle;
	twice.insert( twice.end(), triangle.begin(), triangle.end() );

	ModelAsset       asset  = MakeSingleNode( "first", twice, { Polygon{ 0, 3, "stone" }, Polygon{ 3, 3, "stone" } } );
	const ModelAsset second = MakeSingleNode( "second", triangle, { Polygon{ 0, 3, "" } } );
	asset.AddNode( "second", second.geometries[0] );

	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "materials.obj" );
	ASSERT_TRUE( ObjFile::Export( path, asset ) );

	const std::string text = ReadText( path );
	EXPECT_EQ( text.find( "usemtl stone" ), text.rfind( "usemtl stone" ) );
	EXPECT_NE( text.find( "o second\nusemtl\n" ), std::string::npos );

	// Note: The second object's faces point at its own positions, after the first object's
	EXPECT_NE( text.find( "f 4 5 6\n" ), std::string::npos );
	ExpectSameAsset( RoundTrip( asset, directory ), asset );
}

TEST( ObjFileExportTests, NodesAreWrittenWhereTheyArePlaced )
{
	// Note: OBJ has no hierarchy, a child moved under a moved parent comes back as a root at the same place
	ModelAsset asset = MakeSingleNode( "child", { PolygonCorner{ 0 }, PolygonCorner{ 1 }, PolygonCorner{ 2 } }, { Polygon{ 0, 3, "" } } );
	ModelNode  group;
	group.name               = "group";
	group.transform.position = Vec3( 10.0f, 0.0f, 0.0f );
	asset.nodes.push_back( group );
	asset.nodes[0].parent             = 1;
	asset.nodes[0].transform.position = Vec3( 0.0f, 2.0f, 0.0f );

	ScopedTempDir    directory;
	const ModelAsset loaded = RoundTrip( asset, directory );

	// Note: The group has no geometry, so it is left out
	ASSERT_EQ( loaded.nodes.size(), 1u );
	EXPECT_EQ( loaded.nodes[0].name, "child" );
	EXPECT_EQ( loaded.nodes[0].parent, ModelNode::kNoIndex );
	EXPECT_TRUE( loaded.geometries[0].positions[1] == Vec3( 11.0f, 2.0f, 0.0f ) );
}

TEST( ObjFileExportTests, TheEngineModelsComeBackTheSame )
{
	ScopedTempDir directory;
	for( const char* name : { "bone", "cube", "dodecahedron", "icosahedron", "octahedron", "plane", "quad", "tetrahedron", "triangle" } )
	{
		ModelAsset original;
		ASSERT_TRUE( ObjFile::Import( std::string( GAIA3_ASSETS_PATH "models/" ) + name + ".obj", original ) ) << name;

		SCOPED_TRACE( name );
		ExpectSameAsset( RoundTrip( original, directory ), original );
	}
}

TEST( ObjFileExportTests, AMissingFolderFails )
{
	ModelAsset asset;
	EXPECT_FALSE( ObjFile::Export( "this/folder/does/not/exist/model.obj", asset ) );
}

TEST( ObjFileImportTests, TheBoneShapeRunsFromJointToJointFacingOut )
{
	// Note: The Model Editor draws skeletons with it, scaled from one joint at the origin to the next at 0 1 0
	ModelAsset asset;
	ASSERT_TRUE( ObjFile::Import( GAIA3_ASSETS_PATH "models/bone.obj", asset ) );
	ASSERT_EQ( asset.geometries.size(), 1u );
	const PolygonMesh& bone = asset.geometries[0];
	ASSERT_EQ( bone.polygons.size(), 8u );

	float lowest  = 1.0f;
	float highest = 0.0f;
	for( const Vec3& position : bone.positions )
	{
		lowest  = std::min( lowest, position.y );
		highest = std::max( highest, position.y );
	}
	EXPECT_FLOAT_EQ( lowest, 0.0f );
	EXPECT_FLOAT_EQ( highest, 1.0f );

	// Note: Each face winds counter-clockwise seen from outside, and its normal agrees
	for( const Polygon& polygon : bone.polygons )
	{
		const Vec3& a       = bone.positions[bone.corners[polygon.firstCorner].position];
		const Vec3& b       = bone.positions[bone.corners[polygon.firstCorner + 1].position];
		const Vec3& c       = bone.positions[bone.corners[polygon.firstCorner + 2].position];
		const Vec3  winding = Cross( b - a, c - a ).Normalized();
		const Vec3  outward = ( a + b + c ) * Scalar( 1.0f / 3.0f ) - Vec3( 0.0f, 0.1f, 0.0f );
		EXPECT_GT( Dot( winding, outward ), 0.0f );
		EXPECT_GT( Dot( winding, bone.normals[bone.corners[polygon.firstCorner].normal] ), 0.999f );
	}
}