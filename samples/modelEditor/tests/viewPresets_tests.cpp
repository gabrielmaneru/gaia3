#include "viewPresets.h"

#include <math/mathHelpers.h>
#include <math/vector.h>
#include <math/vectorTransforms.h>

#include <gtest/gtest.h>

namespace
{
Vec3 GetLook( ViewPreset view )
{
	float yaw   = 0.0f;
	float pitch = 0.0f;
	ViewPresets::GetAngles( view, yaw, pitch );
	return GetDirectionFromAngles( yaw, pitch );
}
} // namespace

TEST( ViewPresetsTests, EachViewLooksDownItsAxis )
{
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Front ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Back ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Right ), Vec3( -1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Left ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Top ), Vec3( 0.0f, -1.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Bottom ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );
}

TEST( ViewPresetsTests, AnglesFindTheirViewAndAnyOtherIsUser )
{
	for( int i = 1; i < kViewPresetCount; ++i )
	{
		float yaw   = 0.0f;
		float pitch = 0.0f;
		ViewPresets::GetAngles( static_cast<ViewPreset>( i ), yaw, pitch );
		EXPECT_EQ( ViewPresets::Find( yaw, pitch ), static_cast<ViewPreset>( i ) ) << ViewPresets::GetName( static_cast<ViewPreset>( i ) );
	}

	// Note: Whole turns apart are the same view, a turned top view isn't one
	EXPECT_EQ( ViewPresets::Find( 360.0f, 0.0f ), ViewPreset::Front );
	EXPECT_EQ( ViewPresets::Find( -270.0f, 0.0f ), ViewPreset::Right );
	EXPECT_EQ( ViewPresets::Find( 30.0f, -90.0f ), ViewPreset::User );
	EXPECT_EQ( ViewPresets::Find( 0.0f, -25.0f ), ViewPreset::User );
	EXPECT_STREQ( ViewPresets::GetName( ViewPreset::User ), "User" );
}
