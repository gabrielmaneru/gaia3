#include "assetFolders.h"
#include "polygonPrimitives.h"
#include "testHelpers.h"

#include <core/model/modelSource.h>
#include <core/physics/colliderAsset.h>
#include <core/system/resourceManager.h>

#include <filesystem>
#include <string>
#include <vector>

namespace
{
std::vector<std::string> GetNames( const std::vector<AssetFolders::MissingFile>& files )
{
	std::vector<std::string> names;
	for( const AssetFolders::MissingFile& file : files )
	{
		names.push_back( file.name );
	}
	return names;
}

ModelSource MakeCube( const std::string& material )
{
	ModelSource source;
	source.AddMesh( "Cube", PolygonPrimitives::MakeCube( 1.0f ) );
	for( Polygon& polygon : source.meshes[0].geometry.polygons )
	{
		polygon.materialSlot = material;
	}
	return source;
}
} // namespace

TEST( AssetFoldersTests, TheyAreNamedAfterTheirProject )
{
	EXPECT_EQ( AssetFolders::GetName( "C:/gaia3/samples/sandbox/assets/" ), "sandbox" );
	EXPECT_EQ( AssetFolders::GetName( "C:\\gaia3\\labs\\_common\\assets" ), "labs" );
	EXPECT_EQ( AssetFolders::GetName( "C:/gaia3/gaia3/assets/" ), "gaia3" );
	EXPECT_EQ( AssetFolders::GetName( "props" ), "props" );
}

TEST( AssetFoldersTests, AnExportedModelMissesTheFilesOfOtherFolders )
{
	ScopedTempDir directory;
	directory.Write( "engine/textures/testShared.png", "" );
	directory.Write( "engine/shaders/default.glsl", "" );
	directory.Write( "labs/materials/testProps.mtl", "newmtl wood\nmap_Kd testPlanks.png\nmap_Bump testShared.png\nnewmtl unused\nmap_Kd testOther.png\n" );
	directory.Write( "labs/textures/testPlanks.png", "" );
	directory.Write( "labs/textures/testOther.png", "" );
	directory.Write( "game/models/testEmpty.obj", "" );

	ResourceManager   manager;
	const std::string labs = directory.PathTo( "labs" );
	const std::string game = directory.PathTo( "game" );
	ASSERT_TRUE( manager.Init( directory.PathTo( "engine" ), game, { labs } ) );

	ModelSource source       = MakeCube( "wood" );
	source.materialLibraries = { "testProps.mtl" };

	// Note: Only an .obj needs the library, and only the materials that the model uses count
	EXPECT_TRUE( GetNames( AssetFolders::FindMissingFiles( manager, source, true, game ) ) == ( std::vector<std::string>{ "testProps.mtl", "testPlanks.png" } ) );
	EXPECT_TRUE( GetNames( AssetFolders::FindMissingFiles( manager, source, false, game ) ) == ( std::vector<std::string>{ "testPlanks.png" } ) );
	EXPECT_EQ( AssetFolders::FindMissingFiles( manager, source, true, game )[0].folder, labs );
	EXPECT_TRUE( AssetFolders::FindMissingFiles( manager, source, true, labs ).empty() );

	// Note: The editor can't find this one either, so the folder isn't the reason
	source                   = MakeCube( "gone" );
	source.materialLibraries = { "testGone.mtl" };
	EXPECT_TRUE( AssetFolders::FindMissingFiles( manager, source, true, game ).empty() );

	MaterialData inside;
	inside.name           = "inside";
	inside.diffuseTexture = "testPlanks";
	source                = MakeCube( "inside" );
	source.materials.push_back( inside );
	EXPECT_TRUE( GetNames( AssetFolders::FindMissingFiles( manager, source, false, game ) ) == ( std::vector<std::string>{ "testPlanks.png" } ) );
}

TEST( AssetFoldersTests, TheFilesOfAModelStayTogether )
{
	ScopedTempDir     directory;
	const std::string bunny = directory.Write( "labs/props/testBunny/testBunny.obj", "" );
	const std::string cube  = directory.Write( "labs/models/testCube.obj", "" );
	const std::string game  = directory.PathTo( "game" );
	directory.Write( "game/props/testTable/testTable.collider", "" );

	ResourceManager   manager;
	const std::string labs = directory.PathTo( "labs" );
	ASSERT_TRUE( manager.Init( "", game, { labs } ) );

	const auto getPathFn = [&manager]( const char* name, const std::string& folder, const std::string& model ) {
		return std::filesystem::path( AssetFolders::GetSavePath<ColliderAsset>( manager, name, folder, model ) ).lexically_relative( folder ).generic_string();
	};
	EXPECT_EQ( getPathFn( "testBunny_hull.collider", labs, bunny ), "props/testBunny/testBunny_hull.collider" );
	EXPECT_EQ( getPathFn( "testCube.collider", labs, cube ), "colliders/testCube.collider" );

	// Note: A new model, or one from another assets folder, gets a folder of its own
	EXPECT_EQ( getPathFn( "testRobot.collider", game, "" ), "testRobot/testRobot.collider" );
	EXPECT_EQ( getPathFn( "testBunny.collider", game, bunny ), "testBunny/testBunny.collider" );
	EXPECT_EQ( getPathFn( "characters/testRobot/testRobot.collider", game, "" ), "characters/testRobot/testRobot.collider" );
	EXPECT_EQ( getPathFn( "testTable.collider", game, bunny ), "props/testTable/testTable.collider" );
}
