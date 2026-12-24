#pragma once

#include <core/math/mathDefines.h>
#include <core/math/vector.h>

// Note: In 2D it is the z of the 3D cross product. Positive when b is counterclockwise from a
inline float Cross( const Vec2& a, const Vec2& b ) { return a.Cross( b ); }
inline Vec3  Cross( const Vec3& a, const Vec3& b ) { return a.Cross( b ); }
// Note: The cross product of x, y and z. w is 0
inline Vec4 Cross( const Vec4& a, const Vec4& b ) { return a.Cross( b ); }

inline float Dot( const Vec2& a, const Vec2& b ) { return a.Dot( b ); }
inline float Dot( const Vec3& a, const Vec3& b ) { return a.Dot( b ); }
inline float Dot( const Vec4& a, const Vec4& b ) { return a.Dot( b ); }

// Note: Goes from a at 0 to b at 1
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

// Note: Gives error when the length is too close to 0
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

// Note: In degrees. With both at 0 it looks along -Z. A positive yaw turns toward -X, and a positive pitch looks up
Vec3 MakeDirection( float yaw, float pitch );

// Note: Two axes of length 1 at right angles to axis and to each other. x, axis and z are right-handed
void GetPerpendicularAxes( const Vec3& axis, Vec3& outX, Vec3& outZ );
