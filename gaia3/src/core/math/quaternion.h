#pragma once

#include <core/math/scalar.h>
#include <core/math/vector.h>

struct Quat
{
	Quat() = default;
	constexpr explicit Quat( float _x, float _y, float _z, float _w )
	    : x( _x ), y( _y ), z( _z ), w( _w )
	{
	}

	// Note: Compares exactly. A quaternion and its negation are the same rotation, but they aren't equal here
	bool operator==( const Quat& rhs ) const = default;

	Quat  operator-() const;
	Quat  operator*( const Quat& rhs ) const;
	Quat& operator*=( const Quat& rhs );
	Quat  operator*( const Scalar& s ) const;
	Quat& operator*=( const Scalar& s );

	static const Quat V_Identity;
	static const Quat V_Zero;

	float x = 0.0f;
	float y = 0.0f;
	float z = 0.0f;
	float w = 1.0f;

	float LengthSq() const;
	float Dot( const Quat& other ) const;

	// Note: Asserts the length isn't 0
	void Normalize();
	Quat Inverse() const;

	Vec3 Rotate( const Vec3& v ) const;
	Vec4 Rotate( const Vec4& v ) const;
};

inline constexpr Quat Quat::V_Identity = Quat();
inline constexpr Quat Quat::V_Zero( 0.0f, 0.0f, 0.0f, 0.0f );
