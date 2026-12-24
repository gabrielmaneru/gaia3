#pragma once

// Note: Front looks at the front of a model, which faces -Z like everything in the engine. User is any other view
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

// Note: The yaw and pitch of the orbit camera, in degrees. Both are 0 for User
void GetAngles( ViewPreset view, float& outYaw, float& outPitch );

// Note: Returns User when no preset has those angles
ViewPreset Find( float yaw, float pitch );
} // namespace ViewPresets
