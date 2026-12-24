#include "viewPresets.h"

#include <core/math/mathHelpers.h>
#include <core/math/vector.h>
#include <core/math/vectorTransforms.h>

#include <gtest/gtest.h>

namespace
{
Vec3 GetLook( ViewPreset view )
{
	float yaw   = 0.0f;
	float pitch = 0.0f;
	ViewPresets::GetAngles( view, yaw, pitch );
	return MakeDirection( yaw, pitch );
}
} // namespace

// Note: The camera looks at that side of the model, so it looks in the opposite direction
TEST( ViewPresetsTests, EachViewLooksAtItsSide )
{
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Front ), Vec3::V_Back, 1e-6f ) );
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Back ), Vec3::V_Front, 1e-6f ) );
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Right ), Vec3::V_Left, 1e-6f ) );
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Left ), Vec3::V_Right, 1e-6f ) );
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Top ), Vec3::V_Down, 1e-6f ) );
	EXPECT_TRUE( IsClose( GetLook( ViewPreset::Bottom ), Vec3::V_Up, 1e-6f ) );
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

	// Note: Angles that differ by whole turns are the same view. A top view that is turned isn't a preset
	EXPECT_EQ( ViewPresets::Find( 360.0f, 0.0f ), ViewPreset::Back );
	EXPECT_EQ( ViewPresets::Find( -180.0f, 0.0f ), ViewPreset::Front );
	EXPECT_EQ( ViewPresets::Find( -270.0f, 0.0f ), ViewPreset::Right );
	EXPECT_EQ( ViewPresets::Find( 30.0f, -90.0f ), ViewPreset::User );
	EXPECT_EQ( ViewPresets::Find( 0.0f, -25.0f ), ViewPreset::User );
	EXPECT_STREQ( ViewPresets::GetName( ViewPreset::User ), "User" );
}
