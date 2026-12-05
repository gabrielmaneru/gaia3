#pragma once

// Note: Like Blender's numpad views, Front looks at a model facing +Z, User is any other view
enum class ViewPreset
{
	User,
	Front,
	Back,
	Right,
	Left,
	Top,
	Bottom
};

constexpr int kViewPresetCount = 7;

namespace ViewPresets
{
const char* GetName( ViewPreset view );

// Note: The orbit camera's yaw and pitch in degrees, 0 for User
void GetAngles( ViewPreset view, float& outYaw, float& outPitch );

// Note: User when no preset looks that way
ViewPreset Find( float yaw, float pitch );
} // namespace ViewPresets
