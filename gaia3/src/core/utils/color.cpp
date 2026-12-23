#include "color.h"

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
