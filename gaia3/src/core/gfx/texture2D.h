#pragma once

#include <core/system/types.h>

enum class TextureInternalFormat
{
	RGB8,
	RGBA8,
	RGB16F,
	RGBA16F,
	Depth24
};

enum class TexturePixelFormat
{
	RGB,
	RGBA,
	Depth
};

enum class TextureDataType
{
	UnsignedByte,
	UnsignedInt,
	Float
};

enum class TextureWrap
{
	Repeat,
	MirroredRepeat,
	ClampToEdge
};

enum class TextureFilter
{
	Nearest,
	Linear
};

// Note: internalFormat is how the GPU stores it. pixelFormat and dataType describe the pixels given to Create
struct TextureProperties
{
	TextureInternalFormat internalFormat = TextureInternalFormat::RGBA8;
	TexturePixelFormat    pixelFormat    = TexturePixelFormat::RGBA;
	TextureDataType       dataType       = TextureDataType::UnsignedByte;
	TextureWrap           wrap           = TextureWrap::Repeat;
	TextureFilter         filter         = TextureFilter::Linear;
	bool                  bMipmaps       = true;

	// Note: For a sampler2DShadow, which compares depths. With a linear filter it also blends the results around
	bool bDepthCompare = false;

	static const TextureProperties V_DefaultColorRGBA;
	static const TextureProperties V_DefaultColorRGB;
	static const TextureProperties V_DefaultDepth;
	static const TextureProperties V_ShadowMap;
	static const TextureProperties V_GBufferRGB;
	static const TextureProperties V_RenderTargetRGBA;
};

// Note: The destructor doesn't release anything. Call Destroy while the OpenGL context is alive
class Texture2D
{
public:
	// Note: Without pixels it creates an empty texture
	bool Create( rect size, const TextureProperties& properties, const void* pixels = nullptr );
	void Destroy();

	// Note: Keeps the properties, but not the contents
	bool Resize( rect size );

	void Bind( u32 unit ) const;

	u32                      GetId() const { return m_Id; }
	rect                     GetSize() const { return m_Size; }
	const TextureProperties& GetProperties() const { return m_Properties; }

private:
	u32               m_Id   = 0;
	rect              m_Size = {};
	TextureProperties m_Properties;
};
