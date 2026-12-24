#include "assetFolders.h"
#include "polygonPrimitives.h"
#include "testHelpers.h"

#include <core/model/modelSource.h>
#include <core/system/resourceManager.h>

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

	ModelSource source       = MakeCube( "wood" );
	source.materialLibraries = { "props.mtl" };

	// Note: Only an .obj needs the library, and only the materials that the model uses count
	EXPECT_TRUE( GetNames( AssetFolders::FindMissingFiles( manager, source, true, game ) ) == ( std::vector<std::string>{ "props.mtl", "planks.png" } ) );
	EXPECT_TRUE( GetNames( AssetFolders::FindMissingFiles( manager, source, false, game ) ) == ( std::vector<std::string>{ "planks.png" } ) );
	EXPECT_EQ( AssetFolders::FindMissingFiles( manager, source, true, game )[0].folder, labs );
	EXPECT_TRUE( AssetFolders::FindMissingFiles( manager, source, true, labs ).empty() );

	// Note: The editor can't find this one either, so the folder isn't the reason
	source                   = MakeCube( "gone" );
	source.materialLibraries = { "gone.mtl" };
	EXPECT_TRUE( AssetFolders::FindMissingFiles( manager, source, true, game ).empty() );

	MaterialData inside;
	inside.name           = "inside";
	inside.diffuseTexture = "planks";
	source                = MakeCube( "inside" );
	source.materials.push_back( inside );
	EXPECT_TRUE( GetNames( AssetFolders::FindMissingFiles( manager, source, false, game ) ) == ( std::vector<std::string>{ "planks.png" } ) );
}
