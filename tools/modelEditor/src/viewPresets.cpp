#include "viewPresets.h"

#include <math/mathHelpers.h>

#include <cmath>

namespace
{
struct ViewAngles
{
	const char* name;
	float       yaw;
	float       pitch;
};

// Note: In ViewPreset's order
constexpr ViewAngles kViews[kViewPresetCount] = { { "User", 0.0f, 0.0f },  { "Front", 0.0f, 0.0f }, { "Back", 180.0f, 0.0f },   { "Right", 90.0f, 0.0f },
	                                              { "Left", -90.0f, 0.0f }, { "Top", 0.0f, -90.0f }, { "Bottom", 0.0f, 90.0f } };
} // namespace

const char* ViewPresets::GetName( ViewPreset view )
{
	return kViews[static_cast<int>( view )].name;
}

void ViewPresets::GetAngles( ViewPreset view, float& outYaw, float& outPitch )
{
	outYaw   = kViews[static_cast<int>( view )].yaw;
	outPitch = kViews[static_cast<int>( view )].pitch;
}

ViewPreset ViewPresets::Find( float yaw, float pitch )
{
	for( int i = 1; i < kViewPresetCount; ++i )
	{
		if( IsSameAngle( yaw, kViews[i].yaw, 1e-3f ) && std::fabs( pitch - kViews[i].pitch ) < 1e-3f )
			return static_cast<ViewPreset>( i );
	}
	return ViewPreset::User;
}
