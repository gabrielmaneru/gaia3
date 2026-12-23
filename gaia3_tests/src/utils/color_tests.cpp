#include <core/system/rtti.h>
#include <core/utils/color.h>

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

// Note: Worked out while compiling, so the named colors are ready before any other static uses them
static_assert( Color::FromHexRGB( 0xFF8000 ).g == 128.0f / 255.0f );
static_assert( Color::V_White.b == 1.0f && Color::V_Red.g == 0.0f );

TEST( ColorTests, NamedColorsAreOpaqueAndDistinct )
{
	const Color named[] = { Color::V_White, Color::V_Black, Color::V_Charcoal, Color::V_Gray, Color::V_LightGray, Color::V_DarkGray, Color::V_Red, Color::V_Green, Color::V_Blue, Color::V_Yellow, Color::V_Cyan, Color::V_Magenta, Color::V_Orange, Color::V_Pink, Color::V_Purple, Color::V_Brown, Color::V_Gold, Color::V_Teal, Color::V_Navy, Color::V_LightBlue, Color::V_SkyBlue, Color::V_SteelBlue, Color::V_LightGreen, Color::V_DarkGreen };
	for( u64 i = 0; i < std::size( named ); ++i )
	{
		EXPECT_FLOAT_EQ( named[i].a, 1.0f ) << i;
		for( u64 j = i + 1; j < std::size( named ); ++j )
		{
			EXPECT_TRUE( named[i] != named[j] ) << i << " and " << j;
		}
	}

	EXPECT_TRUE( Color::V_LightBlue == Color::FromHexRGB( 0xADD8E6 ) );
	EXPECT_LT( Color::V_Charcoal.r, Color::V_DarkGray.r );
	EXPECT_LT( Color::V_DarkGray.r, Color::V_Gray.r );
	EXPECT_LT( Color::V_Gray.r, Color::V_LightGray.r );
}

TEST( ColorTests, ScalingKeepsAlpha )
{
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
