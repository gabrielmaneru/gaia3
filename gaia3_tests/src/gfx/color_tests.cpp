#include <gfx/color.h>
#include <system/rtti.h>

#include <gtest/gtest.h>

TEST( ColorTests, StartsOpaqueBlack )
{
	const Color color;

	EXPECT_TRUE( color == Color( 0.0f, 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( Color::V_Black == color );
}

TEST( ColorTests, FromHexRGBReadsRedGreenBlue )
{
	const Color color = Color::FromHexRGB( 0xFF8000, 0.5f );

	EXPECT_FLOAT_EQ( color.r, 1.0f );
	EXPECT_NEAR( color.g, 128.0f / 255.0f, 1e-6f );
	EXPECT_FLOAT_EQ( color.b, 0.0f );
	EXPECT_FLOAT_EQ( color.a, 0.5f );
	EXPECT_TRUE( Color::FromHexRGB( 0xFFFFFF ) == Color::V_White );
}

TEST( ColorTests, FromHexRGBAReadsAlphaLast )
{
	const Color color = Color::FromHexRGBA( 0x00FF0080 );

	EXPECT_FLOAT_EQ( color.r, 0.0f );
	EXPECT_FLOAT_EQ( color.g, 1.0f );
	EXPECT_FLOAT_EQ( color.b, 0.0f );
	EXPECT_NEAR( color.a, 128.0f / 255.0f, 1e-6f );
	EXPECT_TRUE( Color::FromHexRGBA( 0xFFFFFFFF ) == Color::V_White );
	EXPECT_TRUE( Color::FromHexRGBA( 0xFF000000 ) == Color::V_Red.WithAlpha( 0.0f ) );
}

TEST( ColorTests, ScalingKeepsAlpha )
{
	// Note: Like a light's colour times its intensity, which may go above 1
	const Color scaled = Color( 1.0f, 0.5f, 0.25f, 0.5f ) * 2.0f;

	EXPECT_TRUE( scaled == Color( 2.0f, 1.0f, 0.5f, 0.5f ) );
}

TEST( ColorTests, WithAlphaOnlyChangesAlpha )
{
	EXPECT_TRUE( Color::V_Red.WithAlpha( 0.25f ) == Color( 1.0f, 0.0f, 0.0f, 0.25f ) );
	EXPECT_TRUE( Color::V_Red != Color::V_Red.WithAlpha( 0.25f ) );
}

TEST( ColorTests, SavesAndLoadsAsRGBA )
{
	Json::Value json;
	ASSERT_TRUE( rtti::ValueToJson( Color( 0.25f, 0.5f, 0.75f, 0.5f ), json ) );
	EXPECT_FLOAT_EQ( json["r"].asFloat(), 0.25f );
	EXPECT_FLOAT_EQ( json["a"].asFloat(), 0.5f );

	Color loaded;
	ASSERT_TRUE( rtti::ValueFromJson( json, loaded ) );
	EXPECT_TRUE( loaded == Color( 0.25f, 0.5f, 0.75f, 0.5f ) );
}

TEST( ColorTests, LoadingWithoutAlphaIsOpaque )
{
	Json::Value json( Json::objectValue );
	json["r"] = 1.0;
	json["g"] = 0.5;
	json["b"] = 0.0;

	Color loaded = Color::V_White.WithAlpha( 0.0f );
	ASSERT_TRUE( rtti::ValueFromJson( json, loaded ) );
	EXPECT_TRUE( loaded == Color( 1.0f, 0.5f, 0.0f, 1.0f ) );
}

TEST( ColorTests, LoadingNeedsRedGreenAndBlue )
{
	Json::Value json( Json::objectValue );
	json["r"] = 1.0;
	json["g"] = 0.5;

	Color loaded;
	EXPECT_FALSE( rtti::ValueFromJson( json, loaded ) );
	EXPECT_FALSE( rtti::ValueFromJson( Json::Value( 3.0 ), loaded ) );
}
