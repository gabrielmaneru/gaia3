#pragma once

#include <core/math/mathDefines.h>
#include <core/math/vector.h>

// Note: The z of the cross product in 3D, positive when b turns counterclockwise from a
inline float Cross( const Vec2& a, const Vec2& b ) { return a.Cross( b ); }
inline Vec3  Cross( const Vec3& a, const Vec3& b ) { return a.Cross( b ); }
// Note: Of x, y and z, w is 0
inline Vec4 Cross( const Vec4& a, const Vec4& b ) { return a.Cross( b ); }

inline float Dot( const Vec2& a, const Vec2& b ) { return a.Dot( b ); }
inline float Dot( const Vec3& a, const Vec3& b ) { return a.Dot( b ); }
inline float Dot( const Vec4& a, const Vec4& b ) { return a.Dot( b ); }

// Note: a at 0 and b at 1
inline Vec3 Lerp( const Vec3& a, const Vec3& b, float t ) { return a + ( b - a ) * Scalar( t ); }

// Note: Asserts the length isn't 0
inline Vec2 Normalize( const Vec2& v )
{
	Vec2 normalized = v;
	normalized.Normalize();
	return normalized;
}

inline Vec3 Normalize( const Vec3& v )
{
	Vec3 normalized = v;
	normalized.Normalize();
	return normalized;
}

inline Vec4 Normalize( const Vec4& v )
{
	Vec4 normalized = v;
	normalized.Normalize();
	return normalized;
}

// Note: error when it is too short to have a direction
inline Vec2 NormalizeSafe( const Vec2& v, const Vec2& error = Vec2::V_Zero )
{
	return v.LengthSq() > eps_12 ? Normalize( v ) : error;
}

inline Vec3 NormalizeSafe( const Vec3& v, const Vec3& error = Vec3::V_Zero )
{
	return v.LengthSq() > eps_12 ? Normalize( v ) : error;
}

inline Vec4 NormalizeSafe( const Vec4& v, const Vec4& error = Vec4::V_Zero )
{
	return v.LengthSq() > eps_12 ? Normalize( v ) : error;
}

// Note: Degrees, 0 yaw and pitch look along -Z, positive yaw turns to -X and positive pitch looks up
Vec3 MakeDirection( float yaw, float pitch );

// Note: Two unit axes at right angles to axis and to each other, so x, axis and z make a right-handed basis
void GetPerpendicularAxes( const Vec3& axis, Vec3& outX, Vec3& outZ );
