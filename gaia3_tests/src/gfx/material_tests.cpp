#include "testHelpers.h"

#include <core/gfx/material.h>
#include <core/gfx/shader.h>
#include <core/gfx/texture.h>
#include <core/system/resourceManager.h>

TEST( MaterialTests, OnlyMaterialsWithAMaskAreAlphaTested )
{
	MaterialEntry leaf;
	leaf.data.diffuseTexture = "leaf.tga";
	leaf.data.opacityTexture = "leaf.tga";

	MaterialEntry stone;
	stone.data.diffuseTexture = "stone.tga";

	EXPECT_TRUE( leaf.IsAlphaTested() );
	EXPECT_FALSE( stone.IsAlphaTested() );
}

TEST( MaterialTests, AnUnloadedLibraryHasNoMaterials )
{
	const Material library( "materials/sponza.mtl" );

	EXPECT_EQ( library.GetName(), "sponza" );
	EXPECT_TRUE( library.GetEntries().empty() );
	EXPECT_EQ( library.FindEntry( "" ), nullptr );
	EXPECT_EQ( library.FindEntry( "floor" ), nullptr );
}

TEST( MaterialTests, AnEntryNamesTheShaderAndTexturesOfItsData )
{
	MaterialData data;
	data.shader         = "water";
	data.diffuseTexture = "sea.png";
	data.normalTexture  = "waves.png";

	MaterialEntry                 entry( data );
	std::vector<ResourceRefBase*> references;
	entry.GetReferences( references );

	std::vector<std::string> names;
	for( const ResourceRefBase* reference : references )
	{
		if( !reference->GetName().empty() )
		{
			names.push_back( reference->GetName() );
		}
	}
	EXPECT_EQ( names, std::vector<std::string>( { "water", "sea.png", "waves.png" } ) );

	// Note: A missing color texture shows the checker pattern, and a missing normal map isn't used
	EXPECT_EQ( entry.diffuseTexture.GetFallbackName(), Texture::kErrorName );
	EXPECT_TRUE( entry.normalTexture.GetFallbackName().empty() );
}

TEST( MaterialTests, OnlyAMissingShaderMakesAnEntryFail )
{
	MaterialData data;
	data.name           = "floor";
	data.diffuseTexture = "bricks.png";
	data.normalTexture  = "bumps.png";
	MaterialEntry entry( data );

	LogCapture log;
	EXPECT_FALSE( entry.CheckReferences( "wall" ) );
	EXPECT_TRUE( log.Contains( "error: Material wall: shader default of floor is not available" ) );

	entry.shader.Set( new_shared<Shader>( "default.glsl" ) );
	EXPECT_TRUE( entry.CheckReferences( "wall" ) );
	EXPECT_TRUE( log.Contains( "warning: Material wall: texture bricks.png is not available, using error" ) );
	EXPECT_TRUE( log.Contains( "error: Material wall: the error texture is not available either, using the color alone" ) );
	EXPECT_TRUE( log.Contains( "warning: Material wall: normal map bumps.png of floor is not available, drawing without it" ) );
}

TEST( MaterialTests, ALibraryWithoutAShaderFailsAndKeepsNothing )
{
	ScopedTempDir directory;
	directory.Write( "wall.mtl", "newmtl floor\nshader missing\n" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );
	EXPECT_EQ( manager.FindResource<Material>( "wall", true ), nullptr );
	EXPECT_TRUE( manager.FindResource<Material>( "wall" )->GetEntries().empty() );
}
