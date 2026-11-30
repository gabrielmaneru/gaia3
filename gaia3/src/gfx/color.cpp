#include "color.h"

const Color Color::V_White      = FromHexRGB( 0xFFFFFF );
const Color Color::V_Black      = FromHexRGB( 0x000000 );
const Color Color::V_Charcoal   = FromHexRGB( 0x1A1A1A );
const Color Color::V_Gray       = FromHexRGB( 0x808080 );
const Color Color::V_LightGray  = FromHexRGB( 0xD3D3D3 );
const Color Color::V_DarkGray   = FromHexRGB( 0x404040 );
const Color Color::V_Red        = FromHexRGB( 0xFF0000 );
const Color Color::V_Green      = FromHexRGB( 0x00FF00 );
const Color Color::V_Blue       = FromHexRGB( 0x0000FF );
const Color Color::V_Yellow     = FromHexRGB( 0xFFFF00 );
const Color Color::V_Cyan       = FromHexRGB( 0x00FFFF );
const Color Color::V_Magenta    = FromHexRGB( 0xFF00FF );
const Color Color::V_Orange     = FromHexRGB( 0xFFA500 );
const Color Color::V_Pink       = FromHexRGB( 0xFFC0CB );
const Color Color::V_Purple     = FromHexRGB( 0x800080 );
const Color Color::V_Brown      = FromHexRGB( 0x8B4513 );
const Color Color::V_Gold       = FromHexRGB( 0xFFD700 );
const Color Color::V_Teal       = FromHexRGB( 0x008080 );
const Color Color::V_Navy       = FromHexRGB( 0x000080 );
const Color Color::V_LightBlue  = FromHexRGB( 0xADD8E6 );
const Color Color::V_SkyBlue    = FromHexRGB( 0x87CEEB );
const Color Color::V_LightGreen = FromHexRGB( 0x90EE90 );
const Color Color::V_DarkGreen  = FromHexRGB( 0x006400 );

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
