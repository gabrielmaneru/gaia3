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
	result.bRead = MtlFile::Read( directory.Write( "testMaterial.mtl", text ), result.materials );
	return result;
}

const char* const kLibrary = "newmtl bricks\nKd 1 0 0\nmap_Kd testBricks.png\n"
                             "newmtl fabric\nKd 0 1 0\nshader cloth\n"
                             "newmtl floor\nKd 0 0 1\n";
} // namespace

TEST( MtlFileTests, ReadsColorTextureAndShader )
{
	const ReadResult result = ReadMtlText( "newmtl bricks\nNs 10\nKd 0.5 0.25 1\nmap_Kd testBricks.png\nshader lit\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 1u );

	const MaterialData& bricks = result.materials[0];
	EXPECT_EQ( bricks.name, "bricks" );
	EXPECT_TRUE( bricks.diffuseColor == Color( 0.5f, 0.25f, 1.0f ) );
	EXPECT_EQ( bricks.diffuseTexture, "testBricks.png" );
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
	const ReadResult result = ReadMtlText( "newmtl bricks\nmap_Kd -s 2 2 1 -bm 0.5 textures/testBricks.png\n" );

	ASSERT_TRUE( result.bRead );
	EXPECT_EQ( result.materials[0].diffuseTexture, "textures/testBricks.png" );
}

TEST( MtlFileTests, ReadsTheOpacityMask )
{
	const ReadResult result = ReadMtlText( "newmtl leaf\nmap_Kd testLeaf.tga\nmap_d -imfchan l textures/testLeaf_mask.tga\nnewmtl stone\nmap_Kd testStone.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_EQ( result.materials[0].opacityTexture, "textures/testLeaf_mask.tga" );
	EXPECT_EQ( result.materials[0].diffuseTexture, "testLeaf.tga" );
	EXPECT_TRUE( result.materials[1].opacityTexture.empty() );
}

TEST( MtlFileTests, ReadsNormalMapsFromEveryBumpKeyword )
{
	const ReadResult result = ReadMtlText( "newmtl a\nmap_Bump -bm 1.5 testA_ddn.tga\nnewmtl b\nmap_bump testB_ddn.tga\nnewmtl c\nbump testC_ddn.tga\n"
	                                       "newmtl d\nnorm testD_ddn.tga\nnewmtl e\nmap_Disp testE_disp.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 5u );
	EXPECT_EQ( result.materials[0].normalTexture, "testA_ddn.tga" );
	EXPECT_EQ( result.materials[1].normalTexture, "testB_ddn.tga" );
	EXPECT_EQ( result.materials[2].normalTexture, "testC_ddn.tga" );
	EXPECT_EQ( result.materials[3].normalTexture, "testD_ddn.tga" );

	// Note: map_Disp moves the surface and isn't a normal map
	EXPECT_TRUE( result.materials[4].normalTexture.empty() );
}

TEST( MtlFileTests, ReadsThePbrLines )
{
	const ReadResult result = ReadMtlText( "newmtl metal\nPr 0.25\nPm 1\nnewmtl stone\nmap_Pr -bm 1 testStone_rough.tga\nmap_Pm testStone_metal.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_FLOAT_EQ( result.materials[0].GetRoughness(), 0.25f );
	EXPECT_FLOAT_EQ( result.materials[0].GetMetallic(), 1.0f );

	EXPECT_EQ( result.materials[1].roughnessTexture, "testStone_rough.tga" );
	EXPECT_EQ( result.materials[1].metallicTexture, "testStone_metal.tga" );
	EXPECT_FLOAT_EQ( result.materials[1].GetRoughness(), 1.0f );
	EXPECT_FLOAT_EQ( result.materials[1].GetMetallic(), 1.0f );
}

TEST( MtlFileTests, ReadsTheEmissiveLines )
{
	const ReadResult result = ReadMtlText( "newmtl lamp\nKe 1 0.5 0.25\nnewmtl eyes\nmap_Ke -bm 1 testEyes_glow.png\nnewmtl both\nKe 2 2 2\nmap_Ke testGlow.png\nnewmtl stone\nKd 1 1 1\nnewmtl off\nKe 0 0 0\nmap_Ke testGlow.png\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 5u );
	EXPECT_TRUE( result.materials[0].GetEmissiveColor() == Color( 1.0f, 0.5f, 0.25f ) );
	EXPECT_TRUE( result.materials[0].emissiveTexture.empty() );

	EXPECT_EQ( result.materials[1].emissiveTexture, "testEyes_glow.png" );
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

	// Note: sqrt( 2 / ( Ns + 2 ) ) with an Ns of 7.84
	EXPECT_NEAR( result.materials[0].GetRoughness(), 0.4508f, 1e-3f );
	EXPECT_FLOAT_EQ( result.materials[0].GetMetallic(), 0.0f );

	EXPECT_FLOAT_EQ( result.materials[1].GetRoughness(), 0.5f );
	EXPECT_FLOAT_EQ( result.materials[1].GetMetallic(), 0.0f );

	EXPECT_FLOAT_EQ( result.materials[2].GetRoughness(), 0.8f );
}

TEST( MtlFileTests, AmbientAndShininessMapsAreNotPbr )
{
	// Note: map_Ka is the ambient color, and often repeats the color texture
	const ReadResult result = ReadMtlText( "newmtl bricks\nmap_Ka testBricks.tga\nmap_Ns testBricks_spec.tga\n" );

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
	const ReadResult result = ReadMtlText( "newmtl leaf\nmap_Kd testLeaf.tga\ntwo_sided\nnewmtl stone\nmap_Kd testStone.tga\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_TRUE( result.materials[0].bTwoSided );

	EXPECT_FALSE( result.materials[1].bTwoSided );
}

TEST( MtlFileTests, DissolveValuesAreIgnored )
{
	// Note: Some programs write d 0 for opaque materials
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
	EXPECT_EQ( result.materials[0].diffuseTexture, "testBricks.png" );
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
	const ReadResult result = ReadMtlText( "Kd 0.5 0.5 0.5\nmap_Kd testStone.png\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 1u );
	EXPECT_EQ( result.materials[0].name, "" );
	EXPECT_EQ( result.materials[0].diffuseTexture, "testStone.png" );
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
	const ReadResult result = ReadMtlText( "newmtl bricks\r\nKd 0.5 0.5 0.5\r\nmap_Kd testBricks.png\r\nnewmtl stone\r\n" );

	ASSERT_TRUE( result.bRead );
	ASSERT_EQ( result.materials.size(), 2u );
	EXPECT_EQ( result.materials[0].name, "bricks" );
	EXPECT_EQ( result.materials[0].diffuseTexture, "testBricks.png" );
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
	const std::string path = directory.Write( "testLibrary.mtl", "# made by hand\nnewmtl bricks\nKa 0.1 0.1 0.1\nKd 0.5 0.5 0.5\nmap_Kd -bm 1 testBricks.png\nillum 2\n\nnewmtl stone\nKd 1 1 1\n" );

	std::vector<MaterialData> materials;
	ASSERT_TRUE( MtlFile::Read( path, materials ) );
	materials[0].diffuseColor  = Color( 1.0f, 0.0f, 0.0f );
	materials[0].emissiveColor = Color( 0.0f, 0.25f, 0.0f );
	ASSERT_TRUE( MtlFile::Write( path, materials ) );

	std::ifstream     file( path );
	std::stringstream text;
	text << file.rdbuf();
	EXPECT_EQ( text.str(), "# made by hand\nnewmtl bricks\nKa 0.1 0.1 0.1\nKd 1 0 0\nmap_Kd -bm 1 testBricks.png\nillum 2\nKe 0 0.25 0\n\nnewmtl stone\nKd 1 1 1\n" );
}

TEST( MtlFileTests, WrittenMaterialsReadBackTheSame )
{
	MaterialData glow;
	glow.name             = "glow";
	glow.diffuseColor     = Color( 0.25f, 0.5f, 1.0f );
	glow.emissiveColor    = Color( 2.0f, 1.0f, 0.0f );
	glow.emissiveTexture  = "testGlow.png";
	glow.diffuseTexture   = "testBase.png";
	glow.opacityTexture   = "testMask.png";
	glow.normalTexture    = "testBase_ddn.png";
	glow.roughness        = 0.3f;
	glow.metallic         = 1.0f;
	glow.roughnessTexture = "testRough.png";
	glow.metallicTexture  = "testMetal.png";
	glow.shininess        = 12.0f;
	glow.shader           = "lit";
	glow.bTwoSided        = true;
	MaterialData plain;
	plain.name = "plain";

	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "testNew.mtl" );
	ASSERT_TRUE( MtlFile::Write( path, { glow } ) );
	ASSERT_TRUE( MtlFile::Write( path, { glow, plain } ) );

	std::vector<MaterialData> read;
	ASSERT_TRUE( MtlFile::Read( path, read ) );
	ASSERT_EQ( read.size(), 2u );
	EXPECT_EQ( read[0].name, "glow" );
	EXPECT_TRUE( read[0].diffuseColor == glow.diffuseColor );
	EXPECT_TRUE( read[0].GetEmissiveColor() == Color( 2.0f, 1.0f, 0.0f ) );
	EXPECT_EQ( read[0].emissiveTexture, "testGlow.png" );
	EXPECT_EQ( read[0].diffuseTexture, "testBase.png" );
	EXPECT_EQ( read[0].opacityTexture, "testMask.png" );
	EXPECT_EQ( read[0].normalTexture, "testBase_ddn.png" );
	EXPECT_FLOAT_EQ( read[0].roughness, 0.3f );
	EXPECT_FLOAT_EQ( read[0].metallic, 1.0f );
	EXPECT_EQ( read[0].roughnessTexture, "testRough.png" );
	EXPECT_EQ( read[0].metallicTexture, "testMetal.png" );
	EXPECT_FLOAT_EQ( read[0].shininess, 12.0f );
	EXPECT_EQ( read[0].shader, "lit" );
	EXPECT_TRUE( read[0].bTwoSided );
	EXPECT_EQ( read[1].name, "plain" );
	EXPECT_FALSE( read[1].emissiveColor.has_value() );
}

TEST( MtlFileTests, RemovedValuesLoseTheirLines )
{
	ScopedTempDir     directory;
	const std::string path = directory.Write( "testLibrary.mtl", "newmtl leaf\nmap_Kd testLeaf.png\nmap_d testLeaf_mask.png\ntwo_sided\nKe 1 1 1\n" );

	std::vector<MaterialData> materials;
	ASSERT_TRUE( MtlFile::Read( path, materials ) );
	materials[0].opacityTexture.clear();
	materials[0].bTwoSided = false;
	materials[0].emissiveColor.reset();
	ASSERT_TRUE( MtlFile::Write( path, materials ) );

	std::vector<MaterialData> read;
	ASSERT_TRUE( MtlFile::Read( path, read ) );
	EXPECT_EQ( read[0].diffuseTexture, "testLeaf.png" );
	EXPECT_TRUE( read[0].opacityTexture.empty() );
	EXPECT_FALSE( read[0].bTwoSided );
	EXPECT_FALSE( read[0].emissiveColor.has_value() );
}
