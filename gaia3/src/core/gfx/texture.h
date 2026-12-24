#pragma once

#include <core/gfx/texture2D.h>
#include <core/system/resource.h>

#include <string_view>
#include <vector>

// The pixels of an image as RGBA, from the bottom row up, as OpenGL expects them
struct TextureData
{
	u32             width  = 0;
	u32             height = 0;
	std::vector<u8> pixels;

	// Note: The channels that the file had, 2 or 4 when there is alpha. The pixels are always RGBA
	u32 fileChannels = 0;

	// Note: Turns a DirectX normal map (green down) into an OpenGL one
	void FlipGreen();
};

// Read from a .meta file next to the image
struct TextureImportSettings
{
	TextureProperties properties = TextureProperties::V_DefaultColorRGBA;
	bool              bFlipGreen = false;
};

class Texture : public Resource, public Texture2D
{
	RTTI_DECLARE_RESOURCE( Texture )
public:
	static constexpr const char* kErrorName = "error";

	explicit Texture( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	static bool ReadImage( std::string_view path, TextureData& outData );

	// Note: Has filter (nearest, linear), wrap (repeat, mirror, clamp), mipmaps and flipGreen. Settings that aren't in the file stay as they are
	static bool ReadImportSettings( std::string_view metaPath, TextureImportSettings& inOutSettings );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: Whether the file had alpha, as an opaque one is added when it doesn't
	bool HasAlphaChannel() const { return m_bHasAlphaChannel; }

private:
	bool m_bHasAlphaChannel = false;
};
