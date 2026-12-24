#include "testHelpers.h"

#include <core/model/formats/mtlFile.h>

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
	result.bRead = MtlFile::Read( directory.Write( "material.mtl", text ), result.materials );
	return result;
}

const char* const kLibrary = "newmtl bricks\nKd 1 0 0\nmap_Kd bricks.png\n"
                             "newmtl fabric\nKd 0 1 0\nshader cloth\n"
                             "newmtl floor\nKd 0 0 1\n";
} // namespace

TEST( MtlFileTests, ReadsColorTextureAndShader )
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

TEST( MtlFileTests, MissingLinesKeepTheDefaults )
{
	const ReadResult result = ReadMtlText( "# only a comment\nnewmtl plain\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 1u );
	EXPECT_TRUE( result.materials[0].diffuseColor == Color( 1.0f, 1.0f, 1.0f ) );
	EXPECT_TRUE( result.materials[0].diffuseTexture.empty() );
	EXPECT_EQ( result.materials[0].shader, "default" );
}

TEST( MtlFileTests, TextureOptionsComeBeforeTheFileName )
{
	const ReadResult result = ReadMtlText( "newmtl bricks\nmap_Kd -s 2 2 1 -bm 0.5 textures/bricks.png\n" );

	ASSERT_TRUE( result.bRead );
	EXPECT_EQ( result.materials[0].diffuseTexture, "textures/bricks.png" );
}

TEST( MtlFileTests, ReadsTheOpacityMask )
{
	const ReadResult result = ReadMtlText( "newmtl leaf\nmap_Kd leaf.tga\nmap_d -imfchan l textures/leaf_mask.tga\nnewmtl stone\nmap_Kd stone.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_EQ( result.materials[0].opacityTexture, "textures/leaf_mask.tga" );
	EXPECT_EQ( result.materials[0].diffuseTexture, "leaf.tga" );
	EXPECT_TRUE( result.materials[1].opacityTexture.empty() );
}

TEST( MtlFileTests, ReadsNormalMapsFromEveryBumpKeyword )
{
	const ReadResult result = ReadMtlText( "newmtl a\nmap_Bump -bm 1.5 a_ddn.tga\nnewmtl b\nmap_bump b_ddn.tga\nnewmtl c\nbump c_ddn.tga\n"
	                                       "newmtl d\nnorm d_ddn.tga\nnewmtl e\nmap_Disp e_disp.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 5u );
	EXPECT_EQ( result.materials[0].normalTexture, "a_ddn.tga" );
	EXPECT_EQ( result.materials[1].normalTexture, "b_ddn.tga" );
	EXPECT_EQ( result.materials[2].normalTexture, "c_ddn.tga" );
	EXPECT_EQ( result.materials[3].normalTexture, "d_ddn.tga" );

	// Note: map_Disp moves the surface and isn't a normal map
	EXPECT_TRUE( result.materials[4].normalTexture.empty() );
}

TEST( MtlFileTests, ReadsThePbrLines )
{
	const ReadResult result = ReadMtlText( "newmtl metal\nPr 0.25\nPm 1\nnewmtl stone\nmap_Pr -bm 1 stone_rough.tga\nmap_Pm stone_metal.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_FLOAT_EQ( result.materials[0].GetRoughness(), 0.25f );
	EXPECT_FLOAT_EQ( result.materials[0].GetMetallic(), 1.0f );

	EXPECT_EQ( result.materials[1].roughnessTexture, "stone_rough.tga" );
	EXPECT_EQ( result.materials[1].metallicTexture, "stone_metal.tga" );
	EXPECT_FLOAT_EQ( result.materials[1].GetRoughness(), 1.0f );
	EXPECT_FLOAT_EQ( result.materials[1].GetMetallic(), 1.0f );
}

TEST( MtlFileTests, ReadsTheEmissiveLines )
{
	const ReadResult result = ReadMtlText( "newmtl lamp\nKe 1 0.5 0.25\nnewmtl eyes\nmap_Ke -bm 1 eyes_glow.png\nnewmtl both\nKe 2 2 2\nmap_Ke glow.png\nnewmtl stone\nKd 1 1 1\nnewmtl off\nKe 0 0 0\nmap_Ke glow.png\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 5u );
	EXPECT_TRUE( result.materials[0].GetEmissiveColor() == Color( 1.0f, 0.5f, 0.25f ) );
	EXPECT_TRUE( result.materials[0].emissiveTexture.empty() );

	EXPECT_EQ( result.materials[1].emissiveTexture, "eyes_glow.png" );
	EXPECT_TRUE( result.materials[1].GetEmissiveColor() == Color::V_White );
	EXPECT_TRUE( result.materials[2].GetEmissiveColor() == Color( 2.0f, 2.0f, 2.0f ) );

	EXPECT_TRUE( result.materials[3].GetEmissiveColor() == Color::V_Black );
	EXPECT_FALSE( result.materials[3].emissiveColor.has_value() );
	EXPECT_TRUE( result.materials[4].GetEmissiveColor() == Color::V_Black );
}

TEST( MtlFileTests, InvalidEmissiveColorsFail )
{
	EXPECT_FALSE( ReadMtlText( "newmtl bad\nKe bright\n" ).bRead );
}

TEST( MtlFileTests, OldMaterialsGetRoughnessFromTheirShininess )
{
	const ReadResult result = ReadMtlText( "newmtl old\nNs 7.843137\nnewmtl plain\nKd 1 1 1\nnewmtl both\nNs 100\nPr 0.8\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 3u );

	// Note: sqrt( 2 / ( Ns + 2 ) ) for the 7.84 of Sponza
	EXPECT_NEAR( result.materials[0].GetRoughness(), 0.4508f, 1e-3f );
	EXPECT_FLOAT_EQ( result.materials[0].GetMetallic(), 0.0f );

	EXPECT_FLOAT_EQ( result.materials[1].GetRoughness(), 0.5f );
	EXPECT_FLOAT_EQ( result.materials[1].GetMetallic(), 0.0f );

	EXPECT_FLOAT_EQ( result.materials[2].GetRoughness(), 0.8f );
}

TEST( MtlFileTests, AmbientAndShininessMapsAreNotPbr )
{
	// Note: map_Ka is the ambient color, and often repeats the color texture, like in the original Sponza
	const ReadResult result = ReadMtlText( "newmtl bricks\nmap_Ka bricks.tga\nmap_Ns bricks_spec.tga\n" );

	ASSERT_TRUE( result.bRead );
	EXPECT_TRUE( result.materials[0].metallicTexture.empty() );
	EXPECT_TRUE( result.materials[0].roughnessTexture.empty() );
}

TEST( MtlFileTests, InvalidPbrValuesFail )
{
	LogCapture log;

	EXPECT_FALSE( ReadMtlText( "newmtl bad\nPr rough\n" ).bRead );
	EXPECT_TRUE( log.Contains( "error: Material: invalid Pr at" ) );
}

TEST( MtlFileTests, ReadsTheTwoSidedLine )
{
	const ReadResult result = ReadMtlText( "newmtl leaf\nmap_Kd leaf.tga\ntwo_sided\nnewmtl stone\nmap_Kd stone.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_TRUE( result.materials[0].bTwoSided );

	EXPECT_FALSE( result.materials[1].bTwoSided );
}

TEST( MtlFileTests, DissolveValuesAreIgnored )
{
	// Note: Some programs write d 0 for opaque materials, like in Sponza
	const ReadResult result = ReadMtlText( "newmtl glass\nd 0.000000\nTr 1.0\n" );

	ASSERT_TRUE( result.bRead );
	EXPECT_TRUE( result.materials[0].opacityTexture.empty() );
}

TEST( MtlFileTests, ReadsEveryMaterialOfALibraryInOrder )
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

TEST( MtlFileTests, AFileWithoutNewmtlIsOneUnnamedMaterial )
{
	const ReadResult result = ReadMtlText( "Kd 0.5 0.5 0.5\nmap_Kd stone.png\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 1u );
	EXPECT_EQ( result.materials[0].name, "" );
	EXPECT_EQ( result.materials[0].diffuseTexture, "stone.png" );
}

TEST( MtlFileTests, AnEmptyFileIsOneDefaultMaterial )
{
	const ReadResult result = ReadMtlText( "" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 1u );
	EXPECT_EQ( result.materials[0].shader, "default" );
}

TEST( MtlFileTests, RepeatedNamesAreReported )
{
	LogCapture       log;
	const ReadResult result = ReadMtlText( "newmtl a\nKd 1 0 0\nnewmtl b\nnewmtl a\nKd 0 1 0\n" );

	ASSERT_TRUE( result.bRead );
	EXPECT_EQ( result.materials.size(), 3u );
	EXPECT_TRUE( log.Contains( "defines a twice, the first one is used" ) );
}

TEST( MtlFileTests, InvalidColorsFail )
{
	LogCapture log;

	EXPECT_FALSE( ReadMtlText( "newmtl bad\nKd 1 x 0\n" ).bRead );
	EXPECT_TRUE( log.Contains( "error: Material: invalid color at" ) );
}

TEST( MtlFileTests, MissingFilesFail )
{
	std::vector<MaterialData> materials;

	EXPECT_FALSE( MtlFile::Read( "this/file/does/not/exist.mtl", materials ) );
}

TEST( MtlFileTests, HandlesWindowsLineEndings )
{
	const ReadResult result = ReadMtlText( "newmtl bricks\r\nKd 0.5 0.5 0.5\r\nmap_Kd bricks.png\r\nnewmtl stone\r\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_EQ( result.materials[0].name, "bricks" );
	EXPECT_EQ( result.materials[0].diffuseTexture, "bricks.png" );
	EXPECT_EQ( result.materials[1].name, "stone" );
}

TEST( MtlFileTests, TheEngineMaterialsRead )
{
	std::vector<MaterialData> error;
	ASSERT_TRUE( MtlFile::Read( GAIA3_ASSETS_PATH "materials/error.mtl", error ) );
	ASSERT_EQ( error.size(), 1u );
	EXPECT_EQ( error[0].diffuseTexture, "error.bmp" );
	EXPECT_EQ( error[0].shader, "default" );

	std::vector<MaterialData> fallback;
	ASSERT_TRUE( MtlFile::Read( GAIA3_ASSETS_PATH "materials/default.mtl", fallback ) );
	ASSERT_EQ( fallback.size(), 1u );
	EXPECT_TRUE( fallback[0].diffuseTexture.empty() );
}

TEST( MtlFileTests, WritingKeepsWhatDidntChange )
{
	ScopedTempDir     directory;
	const std::string path = directory.Write( "library.mtl", "# made by hand\nnewmtl bricks\nKa 0.1 0.1 0.1\nKd 0.5 0.5 0.5\nmap_Kd -bm 1 bricks.png\nillum 2\n\nnewmtl stone\nKd 1 1 1\n" );

	std::vector<MaterialData> materials;
	ASSERT_TRUE( MtlFile::Read( path, materials ) );
	materials[0].diffuseColor  = Color( 1.0f, 0.0f, 0.0f );
	materials[0].emissiveColor = Color( 0.0f, 0.25f, 0.0f );
	ASSERT_TRUE( MtlFile::Write( path, materials ) );

	std::ifstream     file( path );
	std::stringstream text;
	text << file.rdbuf();
	EXPECT_EQ( text.str(), "# made by hand\nnewmtl bricks\nKa 0.1 0.1 0.1\nKd 1 0 0\nmap_Kd -bm 1 bricks.png\nillum 2\nKe 0 0.25 0\n\nnewmtl stone\nKd 1 1 1\n" );
}

TEST( MtlFileTests, WrittenMaterialsReadBackTheSame )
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

	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "new.mtl" );
	ASSERT_TRUE( MtlFile::Write( path, { glow } ) );
	ASSERT_TRUE( MtlFile::Write( path, { glow, plain } ) );

	std::vector<MaterialData> read;
	ASSERT_TRUE( MtlFile::Read( path, read ) );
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

TEST( MtlFileTests, RemovedValuesLoseTheirLines )
{
	ScopedTempDir     directory;
	const std::string path = directory.Write( "library.mtl", "newmtl leaf\nmap_Kd leaf.png\nmap_d leaf_mask.png\ntwo_sided\nKe 1 1 1\n" );

	std::vector<MaterialData> materials;
	ASSERT_TRUE( MtlFile::Read( path, materials ) );
	materials[0].opacityTexture.clear();
	materials[0].bTwoSided = false;
	materials[0].emissiveColor.reset();
	ASSERT_TRUE( MtlFile::Write( path, materials ) );

	std::vector<MaterialData> read;
	ASSERT_TRUE( MtlFile::Read( path, read ) );
	EXPECT_EQ( read[0].diffuseTexture, "leaf.png" );
	EXPECT_TRUE( read[0].opacityTexture.empty() );
	EXPECT_FALSE( read[0].bTwoSided );
	EXPECT_FALSE( read[0].emissiveColor.has_value() );
}
