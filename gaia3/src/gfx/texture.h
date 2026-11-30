#pragma once

#include <gfx/texture2D.h>
#include <system/resource.h>

#include <string_view>
#include <vector>

// Note: RGBA from the bottom row, as OpenGL expects
struct TextureData
{
	u32             width  = 0;
	u32             height = 0;
	std::vector<u8> pixels;

	// Note: 2 or 4 with an alpha channel, the pixels are RGBA either way
	u32 fileChannels = 0;

	// Note: Turns a DirectX normal map (green down) into an OpenGL one
	void FlipGreen();
};

// Note: From a .meta file next to the image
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

	// Note: The error texture with a warning when it is missing
	static shared<Texture> FindOrError( std::string_view textureName, std::string_view requester );

	static bool ReadImage( std::string_view path, TextureData& outData );

	// Note: filter (nearest, linear), wrap (repeat, mirror, clamp), mipmaps and flipGreen, missing ones are kept
	static bool ReadImportSettings( std::string_view metaPath, TextureImportSettings& inOutSettings );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: Rather than the opaque alpha added to fill RGBA
	bool HasAlphaChannel() const { return m_bHasAlphaChannel; }

private:
	bool m_bHasAlphaChannel = false;
};
