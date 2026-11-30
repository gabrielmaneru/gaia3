#pragma once

#include <core/types.h>

// Note: Above 1 for a light's colour times its intensity
struct Color
{
	constexpr Color() = default;
	constexpr explicit Color( float _r, float _g, float _b, float _a = 1.0f )
	    : r( _r ), g( _g ), b( _b ), a( _a )
	{
	}

	// Note: From 0xRRGGBB, or 0xRRGGBBAA with alpha last
	static constexpr Color FromHexRGB( u32 hex, float alpha = 1.0f )
	{
		return Color( ( ( hex >> 16 ) & 0xFF ) / 255.0f, ( ( hex >> 8 ) & 0xFF ) / 255.0f, ( hex & 0xFF ) / 255.0f, alpha );
	}
	static constexpr Color FromHexRGBA( u32 hex ) { return FromHexRGB( hex >> 8, ( hex & 0xFF ) / 255.0f ); }

	bool operator==( const Color& rhs ) const;
	bool operator!=( const Color& rhs ) const;

	// Note: Keeps alpha
	Color operator*( float s ) const;

	Color WithAlpha( float alpha ) const;

	// Note: The CSS colours of the same name, except V_Green (pure green), V_DarkGray (darker than V_Gray) and V_Charcoal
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
	static const Color V_LightGreen;
	static const Color V_DarkGreen;

	float r = 0.0f;
	float g = 0.0f;
	float b = 0.0f;
	float a = 1.0f;
};
