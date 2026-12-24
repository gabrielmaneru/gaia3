#pragma once

#include <core/system/types.h>

// Note: The values can be above 1, like for a light's color multiplied by its intensity
struct Color
{
	constexpr Color() = default;
	constexpr explicit Color( float _r, float _g, float _b, float _a = 1.0f )
	    : r( _r ), g( _g ), b( _b ), a( _a )
	{
	}

	// Note: From 0xRRGGBB. The other function takes 0xRRGGBBAA
	static constexpr Color FromHexRGB( u32 hex, float alpha = 1.0f )
	{
		return Color( ( ( hex >> 16 ) & 0xFF ) / 255.0f, ( ( hex >> 8 ) & 0xFF ) / 255.0f, ( hex & 0xFF ) / 255.0f, alpha );
	}
	static constexpr Color FromHexRGBA( u32 hex ) { return FromHexRGB( hex >> 8, ( hex & 0xFF ) / 255.0f ); }

	bool operator==( const Color& rhs ) const;
	bool operator!=( const Color& rhs ) const;

	// Note: Doesn't change the alpha
	Color operator*( float s ) const;

	Color WithAlpha( float alpha ) const;

	// Note: The CSS colors with those names, except V_Green (pure green), V_DarkGray (darker than V_Gray) and V_Charcoal
	static const Color V_White;
	static const Color V_Black;
	static const Color V_Charcoal;
	static const Color V_Gray;
	static const Color V_LightGray;
	static const Color V_DarkGray;
	static const Color V_Red;
	static const Color V_Green;
	static const Color V_Blue;
	static const Color V_Yellow;
	static const Color V_Cyan;
	static const Color V_Magenta;
	static const Color V_Orange;
	static const Color V_Pink;
	static const Color V_Purple;
	static const Color V_Brown;
	static const Color V_Gold;
	static const Color V_Teal;
	static const Color V_Navy;
	static const Color V_LightBlue;
	static const Color V_SkyBlue;
	static const Color V_SteelBlue;
	static const Color V_LightGreen;
	static const Color V_DarkGreen;

	float r = 0.0f;
	float g = 0.0f;
	float b = 0.0f;
	float a = 1.0f;
};

// Note: constexpr, so globals of any file can use them
inline constexpr Color Color::V_White      = FromHexRGB( 0xFFFFFF );
inline constexpr Color Color::V_Black      = FromHexRGB( 0x000000 );
inline constexpr Color Color::V_Charcoal   = FromHexRGB( 0x1A1A1A );
inline constexpr Color Color::V_Gray       = FromHexRGB( 0x808080 );
inline constexpr Color Color::V_LightGray  = FromHexRGB( 0xD3D3D3 );
inline constexpr Color Color::V_DarkGray   = FromHexRGB( 0x404040 );
inline constexpr Color Color::V_Red        = FromHexRGB( 0xFF0000 );
inline constexpr Color Color::V_Green      = FromHexRGB( 0x00FF00 );
inline constexpr Color Color::V_Blue       = FromHexRGB( 0x0000FF );
inline constexpr Color Color::V_Yellow     = FromHexRGB( 0xFFFF00 );
inline constexpr Color Color::V_Cyan       = FromHexRGB( 0x00FFFF );
inline constexpr Color Color::V_Magenta    = FromHexRGB( 0xFF00FF );
inline constexpr Color Color::V_Orange     = FromHexRGB( 0xFFA500 );
inline constexpr Color Color::V_Pink       = FromHexRGB( 0xFFC0CB );
inline constexpr Color Color::V_Purple     = FromHexRGB( 0x800080 );
inline constexpr Color Color::V_Brown      = FromHexRGB( 0x8B4513 );
inline constexpr Color Color::V_Gold       = FromHexRGB( 0xFFD700 );
inline constexpr Color Color::V_Teal       = FromHexRGB( 0x008080 );
inline constexpr Color Color::V_Navy       = FromHexRGB( 0x000080 );
inline constexpr Color Color::V_LightBlue  = FromHexRGB( 0xADD8E6 );
inline constexpr Color Color::V_SkyBlue    = FromHexRGB( 0x87CEEB );
inline constexpr Color Color::V_SteelBlue  = FromHexRGB( 0x4682B4 );
inline constexpr Color Color::V_LightGreen = FromHexRGB( 0x90EE90 );
inline constexpr Color Color::V_DarkGreen  = FromHexRGB( 0x006400 );
