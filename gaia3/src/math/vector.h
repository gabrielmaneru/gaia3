#pragma once

#include <math/scalar.h>

struct Vec2;
struct Vec3;
struct Vec4;

struct Vec2
{
	Vec2() = default;
	explicit Vec2( float _x, float _y )
	    : x( _x ), y( _y )
	{
	}
	explicit Vec2( const Scalar& _s )
	    : x( _s ), y( _s )
	{
	}

	Vec2  operator-() const;
	bool  operator==( const Vec2& rhs ) const;
	bool  operator!=( const Vec2& rhs ) const;
	Vec2  operator+( const Vec2& rhs ) const;
	Vec2& operator+=( const Vec2& rhs );
	Vec2  operator-( const Vec2& rhs ) const;
	Vec2& operator-=( const Vec2& rhs );
	Vec2  operator*( const Vec2& rhs ) const;
	Vec2& operator*=( const Vec2& rhs );
	Vec2  operator*( const Scalar& s ) const;
	Vec2& operator*=( const Scalar& s );

	static const Vec2 V_Zero;
	static const Vec2 V_One;
	static const Vec2 V_Right;
	static const Vec2 V_Up;

	float x = 0.0f;
	float y = 0.0f;

	float LengthSq() const;

	// Note: Asserts the length isn't 0
	void Normalize();
	Vec2 Normalized() const;

	// Note: Zero when it is too short to have a direction
	Vec2 NormalizedSafe() const;

	// Note: Exactly, every component 0
	bool IsZero() const;
};

struct Vec3
{
	Vec3() = default;
	explicit Vec3( float _x, float _y, float _z )
	    : x( _x ), y( _y ), z( _z )
	{
	}
	explicit Vec3( const Scalar& _s )
	    : x( _s ), y( _s ), z( _s )
	{
	}
	explicit Vec3( const Vec2& _v, float _z = 0.0f );
	explicit Vec3( const Vec4& _v );

	Vec3  operator-() const;
	bool  operator==( const Vec3& rhs ) const;
	bool  operator!=( const Vec3& rhs ) const;
	Vec3  operator+( const Vec3& rhs ) const;
	Vec3& operator+=( const Vec3& rhs );
	Vec3  operator-( const Vec3& rhs ) const;
	Vec3& operator-=( const Vec3& rhs );
	Vec3  operator*( const Vec3& rhs ) const;
	Vec3& operator*=( const Vec3& rhs );
	Vec3  operator*( const Scalar& s ) const;
	Vec3& operator*=( const Scalar& s );

	static const Vec3 V_Zero;
	static const Vec3 V_One;
	static const Vec3 V_Right;
	static const Vec3 V_Up;
	static const Vec3 V_Front;

	float x = 0.0f;
	float y = 0.0f;
	float z = 0.0f;

	float LengthSq() const;

	// Note: Asserts the length isn't 0
	void Normalize();
	Vec3 Normalized() const;

	// Note: Zero when it is too short to have a direction
	Vec3 NormalizedSafe() const;

	// Note: Exactly, every component 0
	bool IsZero() const;
};

struct Vec4
{
	Vec4() = default;
	explicit Vec4( float _x, float _y, float _z, float _w )
	    : x( _x ), y( _y ), z( _z ), w( _w )
	{
	}
	explicit Vec4( const Scalar& _s )
	    : x( _s ), y( _s ), z( _s ), w( _s )
	{
	}
	explicit Vec4( const Vec2& _v, float _z = 0.0f, float _w = 0.0f );
	explicit Vec4( const Vec3& _v, float _w = 0.0f );

	Vec4  operator-() const;
	bool  operator==( const Vec4& rhs ) const;
	bool  operator!=( const Vec4& rhs ) const;
	Vec4  operator+( const Vec4& rhs ) const;
	Vec4& operator+=( const Vec4& rhs );
	Vec4  operator-( const Vec4& rhs ) const;
	Vec4& operator-=( const Vec4& rhs );
	Vec4  operator*( const Vec4& rhs ) const;
	Vec4& operator*=( const Vec4& rhs );
	Vec4  operator*( const Scalar& s ) const;
	Vec4& operator*=( const Scalar& s );

	static const Vec4 V_Zero;
	static const Vec4 V_One;

	float x = 0.0f;
	float y = 0.0f;
	float z = 0.0f;
	float w = 0.0f;

	float LengthSq() const;

	// Note: Asserts the length isn't 0
	void Normalize();
	Vec4 Normalized() const;

	// Note: Zero when it is too short to have a direction
	Vec4 NormalizedSafe() const;

	// Note: Exactly, every component 0
	bool IsZero() const;
};
