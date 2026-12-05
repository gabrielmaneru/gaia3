#pragma once

#include <math/matrix.h>
#include <math/vector.h>

#define eps_6 1e-6f   // Smallest valid stored float
#define eps_12 1e-12f // Squared lengths and areas: (1e-6)^2
#define eps_18 1e-18f // 3×3: (1e-6)^3
#define eps_24 1e-24f // 4×4: (1e-6)^4

float ToRadians( float degrees );
float ToDegrees( float radians );
float Clamp( float value, float minValue, float maxValue );

// Note: 0 at minValue to 1 at maxValue, clamped, asserts maxValue is above minValue
float Ramp( float value, float minValue, float maxValue );

// Note: Mixed types need the type spelled out, like Min<u64>( a, b )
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

// Note: Degrees moved by whole turns to the nearest reference, so a rotation doesn't spin the long way
float GetNearestTurn( float degrees, float reference );
Vec3  GetNearestTurn( const Vec3& degrees, const Vec3& reference );

// Note: Degrees within epsilon, whole turns apart counting the same
bool IsSameAngle( float a, float b, float epsilon );

// Note: A power of ten giving at least minLines across span, for drawing a grid
float GetGridStep( float span, float minLines );
