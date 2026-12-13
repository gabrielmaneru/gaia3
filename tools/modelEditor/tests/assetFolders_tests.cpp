#include "assetFolders.h"
#include "testHelpers.h"

#include <gfx/model/modelAsset.h>
#include <gfx/model/polygonPrimitives.h>
#include <system/resourceManager.h>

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

ModelAsset MakeCube( const std::string& material )
{
	ModelAsset asset;
	asset.AddMesh( "Cube", PolygonPrimitives::MakeCube( 1.0f ) );
	for( Polygon& polygon : asset.meshes[0].geometry.polygons )
	{
		polygon.materialSlot = material;
	}
	return asset;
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
	directory.Write( "engine/textures/shared.png", "" );
	directory.Write( "engine/shaders/default.glsl", "" );
	directory.Write( "labs/materials/props.mtl", "newmtl wood\nmap_Kd planks.png\nmap_Bump shared.png\nnewmtl unused\nmap_Kd other.png\n" );
	directory.Write( "labs/textures/planks.png", "" );
	directory.Write( "labs/textures/other.png", "" );
	directory.Write( "game/models/empty.obj", "" );

	ResourceManager   manager;
	const std::string labs = directory.PathTo( "labs" );
	const std::string game = directory.PathTo( "game" );
	ASSERT_TRUE( manager.Init( directory.PathTo( "engine" ), game, { labs } ) );

	ModelAsset asset        = MakeCube( "wood" );
	asset.materialLibraries = { "props.mtl" };

	// Note: Only an .obj needs the library, and only what the model uses counts
	EXPECT_TRUE( GetNames( AssetFolders::FindMissingFiles( manager, asset, true, game ) ) == ( std::vector<std::string>{ "props.mtl", "planks.png" } ) );
	EXPECT_TRUE( GetNames( AssetFolders::FindMissingFiles( manager, asset, false, game ) ) == ( std::vector<std::string>{ "planks.png" } ) );
	EXPECT_EQ( AssetFolders::FindMissingFiles( manager, asset, true, game )[0].folder, labs );
	EXPECT_TRUE( AssetFolders::FindMissingFiles( manager, asset, true, labs ).empty() );

	// Note: One the editor can't find either isn't because of the folder
	asset                   = MakeCube( "gone" );
	asset.materialLibraries = { "gone.mtl" };
	EXPECT_TRUE( AssetFolders::FindMissingFiles( manager, asset, true, game ).empty() );

	MaterialData inside;
	inside.name           = "inside";
	inside.diffuseTexture = "planks";
	asset                 = MakeCube( "inside" );
	asset.materials.push_back( inside );
	EXPECT_TRUE( GetNames( AssetFolders::FindMissingFiles( manager, asset, false, game ) ) == ( std::vector<std::string>{ "planks.png" } ) );
}
