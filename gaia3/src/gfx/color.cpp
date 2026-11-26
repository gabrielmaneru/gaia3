#include "color.h"

const Color Color::V_White = Color( 1.0f, 1.0f, 1.0f );
const Color Color::V_Black = Color( 0.0f, 0.0f, 0.0f );
const Color Color::V_Red   = Color( 1.0f, 0.0f, 0.0f );
const Color Color::V_Green = Color( 0.0f, 1.0f, 0.0f );
const Color Color::V_Blue  = Color( 0.0f, 0.0f, 1.0f );

Color Color::FromHexRGB( u32 hex, float alpha )
{
	return Color( ( ( hex >> 16 ) & 0xFF ) / 255.0f, ( ( hex >> 8 ) & 0xFF ) / 255.0f, ( hex & 0xFF ) / 255.0f, alpha );
}

Color Color::FromHexRGBA( u32 hex )
{
	return FromHexRGB( hex >> 8, ( hex & 0xFF ) / 255.0f );
}

bool Color::operator==( const Color& rhs ) const
{
	return r == rhs.r && g == rhs.g && b == rhs.b && a == rhs.a;
}

bool Color::operator!=( const Color& rhs ) const
{
	return !( *this == rhs );
}

Color Color::operator*( float s ) const
{
	return Color( r * s, g * s, b * s, a );
}

Color Color::WithAlpha( float alpha ) const
{
	return Color( r, g, b, alpha );
}
