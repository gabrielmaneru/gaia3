#pragma once

#include <math/vector.h>

Vec3 Cross( const Vec3& a, const Vec3& b );
Vec4 Cross( const Vec4& a, const Vec4& b );

float Dot( const Vec2& a, const Vec2& b );
float Dot( const Vec3& a, const Vec3& b );
float Dot( const Vec4& a, const Vec4& b );

// Note: Degrees, 0 yaw and pitch look along -Z, positive yaw turns to -X and positive pitch looks up
Vec3 GetDirectionFromAngles( float yaw, float pitch );
