#include "testHelpers.h"

#include <gfx/material.h>

#include <fstream>
#include <sstream>

namespace
{
struct ReadResult
{
	bool                      bRead = false;
	std::vector<MaterialData> materials;
};

ReadResult ReadMtlText( const std::string& text )
{
	ScopedTempDir directory;

	ReadResult result;
	result.bRead = Material::ReadMtl( directory.Write( "material.mtl", text ), result.materials );
	return result;
}

const char* const kLibrary = "newmtl bricks\nKd 1 0 0\nmap_Kd bricks.png\n"
                             "newmtl fabric\nKd 0 1 0\nshader cloth\n"
                             "newmtl floor\nKd 0 0 1\n";
} // namespace

TEST( MaterialTests, ReadsColourTextureAndShader )
{
	const ReadResult result = ReadMtlText( "newmtl bricks\nNs 10\nKd 0.5 0.25 1\nmap_Kd bricks.png\nshader lit\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 1u );

	const MaterialData& bricks = result.materials[0];
	EXPECT_EQ( bricks.name, "bricks" );
	EXPECT_TRUE( bricks.diffuseColor == Color( 0.5f, 0.25f, 1.0f ) );
	EXPECT_EQ( bricks.diffuseTexture, "bricks.png" );
	EXPECT_EQ( bricks.shader, "lit" );
}

TEST( MaterialTests, MissingLinesKeepTheDefaults )
{
	const ReadResult result = ReadMtlText( "# only a comment\nnewmtl plain\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 1u );
	EXPECT_TRUE( result.materials[0].diffuseColor == Color( 1.0f, 1.0f, 1.0f ) );
	EXPECT_TRUE( result.materials[0].diffuseTexture.empty() );
	EXPECT_EQ( result.materials[0].shader, "default" );
}

TEST( MaterialTests, TextureOptionsComeBeforeTheFileName )
{
	const ReadResult result = ReadMtlText( "newmtl bricks\nmap_Kd -s 2 2 1 -bm 0.5 textures/bricks.png\n" );

	ASSERT_TRUE( result.bRead );
	EXPECT_EQ( result.materials[0].diffuseTexture, "textures/bricks.png" );
}

TEST( MaterialTests, ReadsTheOpacityMask )
{
	const ReadResult result = ReadMtlText( "newmtl leaf\nmap_Kd leaf.tga\nmap_d -imfchan l textures/leaf_mask.tga\nnewmtl stone\nmap_Kd stone.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_EQ( result.materials[0].opacityTexture, "textures/leaf_mask.tga" );
	EXPECT_EQ( result.materials[0].diffuseTexture, "leaf.tga" );
	EXPECT_TRUE( result.materials[1].opacityTexture.empty() );
}

TEST( MaterialTests, ReadsNormalMapsFromEveryBumpKeyword )
{
	const ReadResult result = ReadMtlText( "newmtl a\nmap_Bump -bm 1.5 a_ddn.tga\nnewmtl b\nmap_bump b_ddn.tga\nnewmtl c\nbump c_ddn.tga\n"
	                                       "newmtl d\nnorm d_ddn.tga\nnewmtl e\nmap_Disp e_disp.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 5u );
	EXPECT_EQ( result.materials[0].normalTexture, "a_ddn.tga" );
	EXPECT_EQ( result.materials[1].normalTexture, "b_ddn.tga" );
	EXPECT_EQ( result.materials[2].normalTexture, "c_ddn.tga" );
	EXPECT_EQ( result.materials[3].normalTexture, "d_ddn.tga" );

	// Note: map_Disp is a displacement map, it moves the surface rather than bending its lighting
	EXPECT_TRUE( result.materials[4].normalTexture.empty() );
}

TEST( MaterialTests, ReadsThePbrLines )
{
	const ReadResult result = ReadMtlText( "newmtl metal\nPr 0.25\nPm 1\nnewmtl stone\nmap_Pr -bm 1 stone_rough.tga\nmap_Pm stone_metal.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_FLOAT_EQ( result.materials[0].GetRoughness(), 0.25f );
	EXPECT_FLOAT_EQ( result.materials[0].GetMetallic(), 1.0f );

	// Note: With only textures, they are used as they are
	EXPECT_EQ( result.materials[1].roughnessTexture, "stone_rough.tga" );
	EXPECT_EQ( result.materials[1].metallicTexture, "stone_metal.tga" );
	EXPECT_FLOAT_EQ( result.materials[1].GetRoughness(), 1.0f );
	EXPECT_FLOAT_EQ( result.materials[1].GetMetallic(), 1.0f );
}

TEST( MaterialTests, ReadsTheEmissiveLines )
{
	const ReadResult result = ReadMtlText( "newmtl lamp\nKe 1 0.5 0.25\nnewmtl eyes\nmap_Ke -bm 1 eyes_glow.png\nnewmtl both\nKe 2 2 2\nmap_Ke glow.png\nnewmtl stone\nKd 1 1 1\nnewmtl off\nKe 0 0 0\nmap_Ke glow.png\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 5u );
	EXPECT_TRUE( result.materials[0].GetEmissiveColor() == Color( 1.0f, 0.5f, 0.25f ) );
	EXPECT_TRUE( result.materials[0].emissiveTexture.empty() );

	// Note: A texture alone shows as painted, a colour with it scales it, even above 1
	EXPECT_EQ( result.materials[1].emissiveTexture, "eyes_glow.png" );
	EXPECT_TRUE( result.materials[1].GetEmissiveColor() == Color::V_White );
	EXPECT_TRUE( result.materials[2].GetEmissiveColor() == Color( 2.0f, 2.0f, 2.0f ) );

	// Note: Without either it gives off nothing, and a black Ke turns its texture off, as the file says
	EXPECT_TRUE( result.materials[3].GetEmissiveColor() == Color::V_Black );
	EXPECT_FALSE( result.materials[3].emissiveColor.has_value() );
	EXPECT_TRUE( result.materials[4].GetEmissiveColor() == Color::V_Black );
}

TEST( MaterialTests, InvalidEmissiveColoursFail )
{
	EXPECT_FALSE( ReadMtlText( "newmtl bad\nKe bright\n" ).bRead );
}

TEST( MaterialTests, WritingKeepsWhatDidntChange )
{
	// Note: Lines this doesn't read and the texture's options stay, the changed colour is replaced where it was and
	// the new emissive colour goes after the material's last line
	ScopedTempDir     directory;
	const std::string path = directory.Write( "library.mtl", "# made by hand\nnewmtl bricks\nKa 0.1 0.1 0.1\nKd 0.5 0.5 0.5\nmap_Kd -bm 1 bricks.png\nillum 2\n\nnewmtl stone\nKd 1 1 1\n" );

	std::vector<MaterialData> materials;
	ASSERT_TRUE( Material::ReadMtl( path, materials ) );
	materials[0].diffuseColor  = Color( 1.0f, 0.0f, 0.0f );
	materials[0].emissiveColor = Color( 0.0f, 0.25f, 0.0f );
	ASSERT_TRUE( Material::WriteMtl( path, materials ) );

	std::ifstream     file( path );
	std::stringstream text;
	text << file.rdbuf();
	EXPECT_EQ( text.str(), "# made by hand\nnewmtl bricks\nKa 0.1 0.1 0.1\nKd 1 0 0\nmap_Kd -bm 1 bricks.png\nillum 2\nKe 0 0.25 0\n\nnewmtl stone\nKd 1 1 1\n" );
}

TEST( MaterialTests, WrittenMaterialsReadBackTheSame )
{
	MaterialData glow;
	glow.name             = "glow";
	glow.diffuseColor     = Color( 0.25f, 0.5f, 1.0f );
	glow.emissiveColor    = Color( 2.0f, 1.0f, 0.0f );
	glow.emissiveTexture  = "glow.png";
	glow.diffuseTexture   = "base.png";
	glow.opacityTexture   = "mask.png";
	glow.normalTexture    = "base_ddn.png";
	glow.roughness        = 0.3f;
	glow.metallic         = 1.0f;
	glow.roughnessTexture = "rough.png";
	glow.metallicTexture  = "metal.png";
	glow.shininess        = 12.0f;
	glow.shader           = "lit";
	glow.bTwoSided        = true;
	MaterialData plain;
	plain.name = "plain";

	// Note: A new file, then a second material added to it
	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "new.mtl" );
	ASSERT_TRUE( Material::WriteMtl( path, { glow } ) );
	ASSERT_TRUE( Material::WriteMtl( path, { glow, plain } ) );

	std::vector<MaterialData> read;
	ASSERT_TRUE( Material::ReadMtl( path, read ) );
	ASSERT_EQ( read.size(), 2u );
	EXPECT_EQ( read[0].name, "glow" );
	EXPECT_TRUE( read[0].diffuseColor == glow.diffuseColor );
	EXPECT_TRUE( read[0].GetEmissiveColor() == Color( 2.0f, 1.0f, 0.0f ) );
	EXPECT_EQ( read[0].emissiveTexture, "glow.png" );
	EXPECT_EQ( read[0].diffuseTexture, "base.png" );
	EXPECT_EQ( read[0].opacityTexture, "mask.png" );
	EXPECT_EQ( read[0].normalTexture, "base_ddn.png" );
	EXPECT_FLOAT_EQ( read[0].roughness, 0.3f );
	EXPECT_FLOAT_EQ( read[0].metallic, 1.0f );
	EXPECT_EQ( read[0].roughnessTexture, "rough.png" );
	EXPECT_EQ( read[0].metallicTexture, "metal.png" );
	EXPECT_FLOAT_EQ( read[0].shininess, 12.0f );
	EXPECT_EQ( read[0].shader, "lit" );
	EXPECT_TRUE( read[0].bTwoSided );
	EXPECT_EQ( read[1].name, "plain" );
	EXPECT_FALSE( read[1].emissiveColor.has_value() );
}

TEST( MaterialTests, RemovedValuesLoseTheirLines )
{
	ScopedTempDir     directory;
	const std::string path = directory.Write( "library.mtl", "newmtl leaf\nmap_Kd leaf.png\nmap_d leaf_mask.png\ntwo_sided\nKe 1 1 1\n" );

	std::vector<MaterialData> materials;
	ASSERT_TRUE( Material::ReadMtl( path, materials ) );
	materials[0].opacityTexture.clear();
	materials[0].bTwoSided = false;
	materials[0].emissiveColor.reset();
	ASSERT_TRUE( Material::WriteMtl( path, materials ) );

	std::vector<MaterialData> read;
	ASSERT_TRUE( Material::ReadMtl( path, read ) );
	EXPECT_EQ( read[0].diffuseTexture, "leaf.png" );
	EXPECT_TRUE( read[0].opacityTexture.empty() );
	EXPECT_FALSE( read[0].bTwoSided );
	EXPECT_FALSE( read[0].emissiveColor.has_value() );
}

TEST( MaterialTests, OldMaterialsGetRoughnessFromTheirShininess )
{
	const ReadResult result = ReadMtlText( "newmtl old\nNs 7.843137\nnewmtl plain\nKd 1 1 1\nnewmtl both\nNs 100\nPr 0.8\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 3u );

	// Note: sqrt( 2 / ( Ns + 2 ) ), about 0.45 for Sponza's 7.84
	EXPECT_NEAR( result.materials[0].GetRoughness(), 0.4508f, 1e-3f );
	EXPECT_FLOAT_EQ( result.materials[0].GetMetallic(), 0.0f );

	EXPECT_FLOAT_EQ( result.materials[1].GetRoughness(), 0.5f );
	EXPECT_FLOAT_EQ( result.materials[1].GetMetallic(), 0.0f );

	// Note: Pr wins over Ns
	EXPECT_FLOAT_EQ( result.materials[2].GetRoughness(), 0.8f );
}

TEST( MaterialTests, AmbientAndShininessMapsAreNotPbr )
{
	// Note: Only the PBR names count, map_Ka is ambient and often the colour texture again, as in the original Sponza
	const ReadResult result = ReadMtlText( "newmtl bricks\nmap_Ka bricks.tga\nmap_Ns bricks_spec.tga\n" );

	ASSERT_TRUE( result.bRead );
	EXPECT_TRUE( result.materials[0].metallicTexture.empty() );
	EXPECT_TRUE( result.materials[0].roughnessTexture.empty() );
}

TEST( MaterialTests, InvalidPbrValuesFail )
{
	LogCapture log;

	EXPECT_FALSE( ReadMtlText( "newmtl bad\nPr rough\n" ).bRead );
	EXPECT_TRUE( log.Contains( "error: Material: invalid Pr at" ) );
}

TEST( MaterialTests, ReadsTheTwoSidedLine )
{
	const ReadResult result = ReadMtlText( "newmtl leaf\nmap_Kd leaf.tga\ntwo_sided\nnewmtl stone\nmap_Kd stone.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_TRUE( result.materials[0].bTwoSided );

	// Note: Materials are one-sided unless they say otherwise
	EXPECT_FALSE( result.materials[1].bTwoSided );
}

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

TEST( MaterialTests, DissolveValuesAreIgnored )
{
	// Note: Exporters often write d 0 for opaque materials, like Sponza does, so only map_d turns on cut-outs
	const ReadResult result = ReadMtlText( "newmtl glass\nd 0.000000\nTr 1.0\n" );

	ASSERT_TRUE( result.bRead );
	EXPECT_TRUE( result.materials[0].opacityTexture.empty() );
}

TEST( MaterialTests, ReadsEveryMaterialOfALibraryInOrder )
{
	const ReadResult result = ReadMtlText( kLibrary );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 3u );

	EXPECT_EQ( result.materials[0].name, "bricks" );
	EXPECT_EQ( result.materials[0].diffuseTexture, "bricks.png" );
	EXPECT_TRUE( result.materials[0].diffuseColor == Color( 1.0f, 0.0f, 0.0f ) );

	EXPECT_EQ( result.materials[1].name, "fabric" );
	EXPECT_TRUE( result.materials[1].diffuseTexture.empty() );
	EXPECT_EQ( result.materials[1].shader, "cloth" );

	EXPECT_EQ( result.materials[2].name, "floor" );
	EXPECT_TRUE( result.materials[2].diffuseColor == Color( 0.0f, 0.0f, 1.0f ) );
	EXPECT_EQ( result.materials[2].shader, "default" );
}

TEST( MaterialTests, AFileWithoutNewmtlIsOneUnnamedMaterial )
{
	const ReadResult result = ReadMtlText( "Kd 0.5 0.5 0.5\nmap_Kd stone.png\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 1u );
	EXPECT_EQ( result.materials[0].name, "" );
	EXPECT_EQ( result.materials[0].diffuseTexture, "stone.png" );
}

TEST( MaterialTests, AnEmptyFileIsOneDefaultMaterial )
{
	const ReadResult result = ReadMtlText( "" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 1u );
	EXPECT_EQ( result.materials[0].shader, "default" );
}

TEST( MaterialTests, RepeatedNamesAreReported )
{
	LogCapture       log;
	const ReadResult result = ReadMtlText( "newmtl a\nKd 1 0 0\nnewmtl b\nnewmtl a\nKd 0 1 0\n" );

	ASSERT_TRUE( result.bRead );
	EXPECT_EQ( result.materials.size(), 3u );
	EXPECT_TRUE( log.Contains( "defines a twice, the first one is used" ) );
}

TEST( MaterialTests, InvalidColoursFail )
{
	LogCapture log;

	EXPECT_FALSE( ReadMtlText( "newmtl bad\nKd 1 x 0\n" ).bRead );
	EXPECT_TRUE( log.Contains( "error: Material: invalid colour at" ) );
}

TEST( MaterialTests, MissingFilesFail )
{
	std::vector<MaterialData> materials;

	EXPECT_FALSE( Material::ReadMtl( "this/file/does/not/exist.mtl", materials ) );
}

TEST( MaterialTests, HandlesWindowsLineEndings )
{
	const ReadResult result = ReadMtlText( "newmtl bricks\r\nKd 0.5 0.5 0.5\r\nmap_Kd bricks.png\r\nnewmtl stone\r\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_EQ( result.materials[0].name, "bricks" );
	EXPECT_EQ( result.materials[0].diffuseTexture, "bricks.png" );
	EXPECT_EQ( result.materials[1].name, "stone" );
}

TEST( MaterialTests, AnUnloadedLibraryHasNoMaterials )
{
	const Material library( "materials/sponza.mtl" );

	EXPECT_EQ( library.GetName(), "sponza" );
	EXPECT_TRUE( library.GetEntries().empty() );
	EXPECT_EQ( library.FindEntry( "" ), nullptr );
	EXPECT_EQ( library.FindEntry( "floor" ), nullptr );
}

TEST( MaterialTests, MissingLibrariesFallBackToErrorWithAWarning )
{
	LogCapture log;

	// Note: There is no session here, so the error library is missing too
	EXPECT_EQ( Material::FindOrError( "test", "ModelComponent" ), nullptr );
	EXPECT_TRUE( log.Contains( "warning: ModelComponent: material test is not available, using error" ) );
	EXPECT_TRUE( log.Contains( "error: ModelComponent: the error material is not available either" ) );
}

TEST( MaterialTests, TheErrorEntryIsReportedWhenItIsMissing )
{
	LogCapture log;

	// Note: There is no session here, so the error library can't be found
	EXPECT_EQ( Material::FindErrorEntry( "Model sponza" ), nullptr );
	EXPECT_TRUE( log.Contains( "error: Model sponza: the error material is not available" ) );
}

TEST( MaterialTests, TheEngineMaterialsRead )
{
	std::vector<MaterialData> error;
	ASSERT_TRUE( Material::ReadMtl( GAIA3_ASSETS_PATH "materials/error.mtl", error ) );
	ASSERT_EQ( error.size(), 1u );
	EXPECT_EQ( error[0].diffuseTexture, "error.bmp" );
	EXPECT_EQ( error[0].shader, "default" );

	std::vector<MaterialData> fallback;
	ASSERT_TRUE( Material::ReadMtl( GAIA3_ASSETS_PATH "materials/default.mtl", fallback ) );
	ASSERT_EQ( fallback.size(), 1u );
	EXPECT_TRUE( fallback[0].diffuseTexture.empty() );
}
