#pragma once

#include <core/types.h>

// Note: A colour as red, green, blue and alpha. Each is 0 to 1 for a colour that can be shown, and alpha 1 is opaque.
// A light's colour goes above 1 once its intensity multiplies it. It starts opaque black
struct Color
{
	Color() = default;
	explicit Color( float _r, float _g, float _b, float _a = 1.0f )
	    : r( _r ), g( _g ), b( _b ), a( _a )
	{
	}

	// Note: From 0xRRGGBB, the way colour pickers and the editor style write them, or 0xRRGGBBAA with alpha last
	static Color FromHexRGB( u32 hex, float alpha = 1.0f );
	static Color FromHexRGBA( u32 hex );

	bool operator==( const Color& rhs ) const;
	bool operator!=( const Color& rhs ) const;

	// Note: Scales red, green and blue and keeps alpha, like a light's colour times its intensity
	Color operator*( float s ) const;

	// Note: The same colour with another alpha
	Color WithAlpha( float alpha ) const;

	static const Color V_White;
	static const Color V_Black;
	static const Color V_Red;
	static const Color V_Green;
	static const Color V_Blue;

	float r = 0.0f;
	float g = 0.0f;
	float b = 0.0f;
	float a = 1.0f;
};
