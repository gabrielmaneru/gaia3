#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

float ToRadians( float degrees );
float ToDegrees( float radians );

// Note: Goes from 0 at minValue to 1 at maxValue, and is clamped outside them. Asserts that maxValue is larger
float Ramp( float value, float minValue, float maxValue );

// Note: Goes from 0 to 1 with t, but starts and ends slowly. It is clamped outside them
float SmoothStep( float t );

// Note: To mix two types, give the one to use, like Min<u64>( a, b )
template <typename T>
constexpr T Min( const T& a, const T& b )
{
	return b < a ? b : a;
}

template <typename T>
constexpr T Max( const T& a, const T& b )
{
	return a < b ? b : a;
}

template <typename T>
constexpr T Clamp( const T& value, const T& minValue, const T& maxValue )
{
	if( value < minValue )
		return minValue;
	if( value > maxValue )
		return maxValue;
	return value;
}

Vec2 Min( const Vec2& a, const Vec2& b );
Vec3 Min( const Vec3& a, const Vec3& b );
Vec4 Min( const Vec4& a, const Vec4& b );
Vec2 Max( const Vec2& a, const Vec2& b );
Vec3 Max( const Vec3& a, const Vec3& b );
Vec4 Max( const Vec4& a, const Vec4& b );

bool IsClose( const Vec2& a, const Vec2& b, float epsilon );
bool IsClose( const Vec3& a, const Vec3& b, float epsilon );
bool IsClose( const Vec4& a, const Vec4& b, float epsilon );
bool IsClose( const Matrix44& a, const Matrix44& b, float epsilon );

// Note: Moves an angle in degrees by whole turns to be as near as possible to reference, so a rotation doesn't go the long way
float GetNearestTurn( float degrees, float reference );
Vec3  GetNearestTurn( const Vec3& degrees, const Vec3& reference );

// Note: Whether two angles in degrees are the same within epsilon. Whole turns don't count
bool IsSameAngle( float a, float b, float epsilon );

// Note: The power of ten that gives at least minLines lines across span, to draw a grid
float GetGridStep( float span, float minLines );
