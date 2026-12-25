#include "testHelpers.h"

#include <core/model/formats/objFile.h>
#include <core/model/polygonMesh.h>
#include <core/math/vectorTransforms.h>

#include <algorithm>
#include <fstream>
#include <sstream>
#include <string>

namespace
{
struct ImportResult
{
	bool            bImported = false;
	ModelDefinition definition;
	ModelDrawData   data;
};

ImportResult ImportObjText( const std::string& text )
{
	ScopedTempDir directory;

	ImportResult result;
	result.bImported = ObjFile::Import( directory.Write( "testMesh.obj", text ), result.definition, result.data );
	return result;
}

const char* const kTriangle = "v 0 0 0\nv 1 0 0\nv 0 1 0\n";
} // namespace

TEST( ObjFileImportTests, MissingFileFails )
{
	ModelDefinition definition;
	ModelDrawData   data;

	EXPECT_FALSE( ObjFile::Import( "this/file/does/not/exist.obj", definition, data ) );
}

TEST( ObjFileImportTests, LoadsTriangleWithAllAttributes )
{
	const ImportResult result = ImportObjText( R"(# comment
o triangle
mtllib testUnused.mtl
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
	const ModelDrawData& data = result.data;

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
	const ImportResult result = ImportObjText( "mtllib testHouse.mtl testExtra.mtl\nmtllib testMore.mtl\n" + std::string( kTriangle ) + "f 1 2 3\n" );

	ASSERT_TRUE( result.bImported );
	EXPECT_EQ( result.data.materialLibraries, ( std::vector<std::string>{ "testHouse.mtl", "testExtra.mtl", "testMore.mtl" } ) );
}

TEST( ObjFileImportTests, EachObjectHasVerticesOfItsOwn )
{
	const ImportResult result = ImportObjText( std::string( kTriangle ) + "o a\nf 1 2 3\no b\nf 1 2 3\n" );

	ASSERT_TRUE( result.bImported );
	EXPECT_EQ( result.data.positions.size(), 6u );
	EXPECT_EQ( result.data.indices.size(), 6u );
}

TEST( ObjFileImportTests, ObjectsBecomeMeshesOnRootBonesOfTheirOwn )
{
	ScopedTempDir     directory;
	const std::string path = directory.Write( "testObjects.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 5 5 5\nv 6 5 5\no a\nf 1 2 3\no b\nf 2 5 4\n" );

	ModelSource source;
	ASSERT_TRUE( ObjFile::Import( path, source ) );

	ASSERT_EQ( source.GetBoneCount(), 2u );
	EXPECT_EQ( source.skeleton.bones[1].name, "b" );
	EXPECT_EQ( source.skeleton.bones[1].parent, SkeletonData::kNoParent );
	EXPECT_FALSE( source.bones[1].bJoint );
	ASSERT_EQ( source.meshes.size(), 2u );
	EXPECT_EQ( source.meshes[1].name, "b" );
	EXPECT_EQ( source.meshes[1].bone, 1u );
	const PolygonMesh& geometry = source.meshes[1].geometry;
	ASSERT_EQ( geometry.positions.size(), 3u );
	EXPECT_TRUE( geometry.positions[0] == Vec3( 1.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( geometry.positions[2] == Vec3( 6.0f, 5.0f, 5.0f ) );
	EXPECT_EQ( geometry.vertices[1].position, 2u );
	EXPECT_TRUE( source.animationLib.IsEmpty() );
}

TEST( ObjFileImportTests, ImportingAgainReplacesThePreviousData )
{
	ScopedTempDir     directory;
	const std::string path = directory.Write( "testMesh.obj", std::string( kTriangle ) + "f 1 2 3\n" );

	ModelDefinition definition;
	ModelDrawData   data;
	ASSERT_TRUE( ObjFile::Import( path, definition, data ) );
	ASSERT_TRUE( ObjFile::Import( path, definition, data ) );

	EXPECT_EQ( data.positions.size(), 3u );
	EXPECT_EQ( data.meshes[0].subMeshes.size(), 1u );
}

TEST( ObjFileImportTests, TheEngineCubeHasUVs )
{
	ModelDefinition definition;
	ModelDrawData   data;
	ASSERT_TRUE( ObjFile::Import( GAIA3_ASSETS_PATH "models/cube.obj", definition, data ) );

	EXPECT_EQ( data.indices.size(), 36u );
	ASSERT_EQ( data.meshes[0].subMeshes.size(), 1u );

	bool bHasUVs = false;
	for( const Vec2& uv : data.uvs )
	{
		bHasUVs = bHasUVs || uv.x != 0.0f || uv.y != 0.0f;
	}
	EXPECT_TRUE( bHasUVs );
}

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

	ASSERT_EQ( actual.vertices.size(), expected.vertices.size() );
	for( u64 i = 0; i < expected.vertices.size(); ++i )
	{
		EXPECT_EQ( actual.vertices[i].position, expected.vertices[i].position ) << "vertex " << i;
		EXPECT_EQ( actual.vertices[i].uv, expected.vertices[i].uv ) << "vertex " << i;
		EXPECT_EQ( actual.vertices[i].normal, expected.vertices[i].normal ) << "vertex " << i;
	}

	ASSERT_EQ( actual.polygons.size(), expected.polygons.size() );
	for( u64 i = 0; i < expected.polygons.size(); ++i )
	{
		EXPECT_EQ( actual.polygons[i].firstVertex, expected.polygons[i].firstVertex ) << "polygon " << i;
		EXPECT_EQ( actual.polygons[i].vertexCount, expected.polygons[i].vertexCount ) << "polygon " << i;
		EXPECT_EQ( actual.polygons[i].materialSlot, expected.polygons[i].materialSlot ) << "polygon " << i;
	}
}

void ExpectSameSource( const ModelSource& actual, const ModelSource& expected )
{
	ASSERT_EQ( actual.GetBoneCount(), expected.GetBoneCount() );
	for( u64 i = 0; i < expected.GetBoneCount(); ++i )
	{
		EXPECT_EQ( actual.skeleton.bones[i].name, expected.skeleton.bones[i].name ) << "bone " << i;
		EXPECT_EQ( actual.skeleton.bones[i].parent, expected.skeleton.bones[i].parent ) << "bone " << i;
	}

	ASSERT_EQ( actual.meshes.size(), expected.meshes.size() );
	for( u64 i = 0; i < expected.meshes.size(); ++i )
	{
		SCOPED_TRACE( "mesh " + std::to_string( i ) );
		EXPECT_EQ( actual.meshes[i].name, expected.meshes[i].name );
		EXPECT_EQ( actual.meshes[i].bone, expected.meshes[i].bone );
		ExpectSameMesh( actual.meshes[i].geometry, expected.meshes[i].geometry );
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

ModelSource RoundTrip( const ModelSource& source, const ScopedTempDir& directory )
{
	const std::string path = directory.PathTo( "testSaved.obj" );
	EXPECT_TRUE( ObjFile::Export( path, source ) );

	ModelSource loaded;
	EXPECT_TRUE( ObjFile::Import( path, loaded ) );
	return loaded;
}

ModelSource MakeSingleMesh( const std::string& name, std::vector<PolygonVertex> vertices, std::vector<Polygon> polygons )
{
	PolygonMesh geometry;
	geometry.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	geometry.vertices  = std::move( vertices );
	geometry.polygons  = std::move( polygons );

	ModelSource source;
	source.AddMesh( name, geometry );
	return source;
}
} // namespace

TEST( ObjFileExportTests, AModelWithEverythingComesBackTheSame )
{
	ScopedTempDir     directory;
	const std::string path = directory.Write( "testSource.obj", R"(mtllib testBricks.mtl testExtra.mtl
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

	ModelSource original;
	ASSERT_TRUE( ObjFile::Import( path, original ) );

	ExpectSameSource( RoundTrip( original, directory ), original );
}

TEST( ObjFileExportTests, VerticesOnlyWriteWhatTheyHave )
{
	ModelSource  source   = MakeSingleMesh( "vertices", { PolygonVertex{ 0 }, PolygonVertex{ 1, 0 }, PolygonVertex{ 2, PolygonVertex::kNoIndex, 0 } }, { Polygon{ 0, 3, "" } } );
	PolygonMesh& geometry = source.meshes[0].geometry;
	geometry.uvs          = { Vec2( 0.5f, 0.5f ) };
	geometry.normals      = { Vec3( 0.0f, 0.0f, 1.0f ) };

	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "testVertices.obj" );
	ASSERT_TRUE( ObjFile::Export( path, source ) );

	EXPECT_NE( ReadText( path ).find( "f 1 2/1 3//1\n" ), std::string::npos );
	ExpectSameSource( RoundTrip( source, directory ), source );
}

TEST( ObjFileExportTests, NumbersComeBackExactly )
{
	// Note: These values need many decimals, so writing a fixed number of digits would round them
	ModelSource source                  = MakeSingleMesh( "numbers", { PolygonVertex{ 0 }, PolygonVertex{ 1 }, PolygonVertex{ 2 } }, { Polygon{ 0, 3, "" } } );
	source.meshes[0].geometry.positions = { Vec3( 0.1f, 1.0f / 3.0f, 123456.789f ), Vec3( -1e-8f, 3.4e38f, 0.0f ), Vec3( 2.0f / 3.0f, -0.0f, 7.0f ) };

	ScopedTempDir directory;
	ExpectSameSource( RoundTrip( source, directory ), source );
}

TEST( ObjFileExportTests, MaterialsAreOnlyNamedWhenTheyChange )
{
	const std::vector<PolygonVertex> triangle = { PolygonVertex{ 0 }, PolygonVertex{ 1 }, PolygonVertex{ 2 } };
	std::vector<PolygonVertex>       twice    = triangle;
	twice.insert( twice.end(), triangle.begin(), triangle.end() );

	ModelSource       source = MakeSingleMesh( "first", twice, { Polygon{ 0, 3, "stone" }, Polygon{ 3, 3, "stone" } } );
	const ModelSource second = MakeSingleMesh( "second", triangle, { Polygon{ 0, 3, "" } } );
	source.AddMesh( "second", second.meshes[0].geometry );

	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "testMaterials.obj" );
	ASSERT_TRUE( ObjFile::Export( path, source ) );

	const std::string text = ReadText( path );
	EXPECT_EQ( text.find( "usemtl stone" ), text.rfind( "usemtl stone" ) );
	EXPECT_NE( text.find( "o second\nusemtl\n" ), std::string::npos );

	EXPECT_NE( text.find( "f 4 5 6\n" ), std::string::npos );
	ExpectSameSource( RoundTrip( source, directory ), source );
}

TEST( ObjFileExportTests, MeshesAreWrittenWhereTheirBonesPlaceThem )
{
	// Note: OBJ files have no hierarchy, so a mesh under a bone that moves it is read back on a root bone at the same place
	ModelSource source     = MakeSingleMesh( "child", { PolygonVertex{ 0 }, PolygonVertex{ 1 }, PolygonVertex{ 2 } }, { Polygon{ 0, 3, "" } } );
	const u32   group      = source.AddBone( "group", ModelSource::kNoIndex, ScaledTransform( Vec3( 10.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) );
	BoneData&   child      = source.skeleton.bones[source.meshes[0].bone];
	child.parent           = group;
	child.defaultTransform = ScaledTransform( Vec3( 0.0f, 2.0f, 0.0f ), Quat(), Vec3::V_One );

	ScopedTempDir     directory;
	const ModelSource loaded = RoundTrip( source, directory );

	ASSERT_EQ( loaded.GetBoneCount(), 1u );
	EXPECT_EQ( loaded.skeleton.bones[0].name, "child" );
	EXPECT_EQ( loaded.skeleton.bones[0].parent, SkeletonData::kNoParent );
	EXPECT_TRUE( loaded.meshes[0].geometry.positions[1] == Vec3( 11.0f, 2.0f, 0.0f ) );
}

TEST( ObjFileExportTests, TheEngineModelsComeBackTheSame )
{
	ScopedTempDir directory;
	for( const char* name : { "bone", "capsule", "cube", "cylinder", "dodecahedron", "icosahedron", "octahedron", "plane", "quad", "sphere", "tetrahedron", "triangle" } )
	{
		ModelSource original;
		ASSERT_TRUE( ObjFile::Import( std::string( GAIA3_ASSETS_PATH "models/" ) + name + ".obj", original ) ) << name;

		SCOPED_TRACE( name );
		ExpectSameSource( RoundTrip( original, directory ), original );
	}
}

// Note: With a skeleton, the bodies of a .collider can move each part, like a car and its door
TEST( ObjFileImportTests, OnlyAModelOfSeveralPartsGetsASkeleton )
{
	const ImportResult one = ImportObjText( std::string( kTriangle ) + "o Part0\nf 1 2 3\n" );
	ASSERT_TRUE( one.bImported );
	EXPECT_TRUE( one.definition.skeletonData.IsEmpty() );
	EXPECT_TRUE( one.data.boneIndices.empty() );

	const ImportResult two = ImportObjText( std::string( kTriangle ) + "o Part0\nf 1 2 3\no Part1\nf 1 2 3\n" );
	ASSERT_TRUE( two.bImported );
	EXPECT_EQ( two.definition.skeletonData.GetBoneCount(), 2u );
	EXPECT_EQ( two.data.boneIndices.size(), two.data.positions.size() );
}

TEST( ObjFileExportTests, AMissingFolderFails )
{
	ModelSource source;
	EXPECT_FALSE( ObjFile::Export( "this/folder/does/not/exist/testModel.obj", source ) );
}

TEST( ObjFileImportTests, TheBoneShapeRunsFromJointToJointFacingOut )
{
	// Note: Two joints, one at the origin and the next at 0 1 0
	ModelSource source;
	ASSERT_TRUE( ObjFile::Import( GAIA3_ASSETS_PATH "models/bone.obj", source ) );
	ASSERT_EQ( source.meshes.size(), 1u );
	const PolygonMesh& bone = source.meshes[0].geometry;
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

	for( const Polygon& polygon : bone.polygons )
	{
		const Vec3& a       = bone.positions[bone.vertices[polygon.firstVertex].position];
		const Vec3& b       = bone.positions[bone.vertices[polygon.firstVertex + 1].position];
		const Vec3& c       = bone.positions[bone.vertices[polygon.firstVertex + 2].position];
		const Vec3  winding = Normalize( Cross( b - a, c - a ) );
		const Vec3  outward = ( a + b + c ) * Scalar( 1.0f / 3.0f ) - Vec3( 0.0f, 0.1f, 0.0f );
		EXPECT_GT( Dot( winding, outward ), 0.0f );
		EXPECT_GT( Dot( winding, bone.normals[bone.vertices[polygon.firstVertex].normal] ), 0.999f );
	}
}
