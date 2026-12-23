#pragma once

#include <core/math/scalar.h>

struct Vec2;
struct Vec3;
struct Vec4;

struct Vec2
{
	Vec2() = default;
	constexpr explicit Vec2( float _x, float _y )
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

	// Note: Asserts s isn't 0
	Vec2  operator/( const Scalar& s ) const;
	Vec2& operator/=( const Scalar& s );

	// Note: 0 is x, 1 is y and so on
	float&       operator[]( int i ) { return ( &x )[i]; }
	const float& operator[]( int i ) const { return ( &x )[i]; }

	static const Vec2 V_Zero;
	static const Vec2 V_One;
	static const Vec2 V_Right;
	static const Vec2 V_Left;
	static const Vec2 V_Up;
	static const Vec2 V_Down;

	float x = 0.0f;
	float y = 0.0f;

	float Length() const;
	float LengthSq() const;

	// Note: Between two points
	float Distance( const Vec2& other ) const;
	float DistanceSq( const Vec2& other ) const;

	float Dot( const Vec2& other ) const;

	// Note: The z of the cross product in 3D, positive when other turns counterclockwise from this one
	float Cross( const Vec2& other ) const;

	// Note: Asserts the length isn't 0
	void Normalize();

	// Note: Exactly, every component 0
	bool IsZero() const;
};

// Note: Known when compiling, so globals in any file can use them
inline constexpr Vec2 Vec2::V_Zero = Vec2();
inline constexpr Vec2 Vec2::V_One( 1.0f, 1.0f );
inline constexpr Vec2 Vec2::V_Right( 1.0f, 0.0f );
inline constexpr Vec2 Vec2::V_Left( -1.0f, 0.0f );
inline constexpr Vec2 Vec2::V_Up( 0.0f, 1.0f );
inline constexpr Vec2 Vec2::V_Down( 0.0f, -1.0f );

struct Vec3
{
	Vec3() = default;
	constexpr explicit Vec3( float _x, float _y, float _z )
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

	// Note: Asserts s isn't 0
	Vec3  operator/( const Scalar& s ) const;
	Vec3& operator/=( const Scalar& s );

	// Note: 0 is x, 1 is y and so on
	float&       operator[]( int i ) { return ( &x )[i]; }
	const float& operator[]( int i ) const { return ( &x )[i]; }

	// Note: Everything with a front, models too, looks to V_Front, -Z, with its right at +X
	static const Vec3 V_Zero;
	static const Vec3 V_One;
	static const Vec3 V_Right;
	static const Vec3 V_Left;
	static const Vec3 V_Up;
	static const Vec3 V_Down;
	static const Vec3 V_Front;
	static const Vec3 V_Back;

	float x = 0.0f;
	float y = 0.0f;
	float z = 0.0f;

	float Length() const;
	float LengthSq() const;

	// Note: Between two points
	float Distance( const Vec3& other ) const;
	float DistanceSq( const Vec3& other ) const;

	float Dot( const Vec3& other ) const;
	Vec3  Cross( const Vec3& other ) const;

	// Note: Asserts the length isn't 0
	void Normalize();

	// Note: Exactly, every component 0
	bool IsZero() const;
};

inline constexpr Vec3 Vec3::V_Zero = Vec3();
inline constexpr Vec3 Vec3::V_One( 1.0f, 1.0f, 1.0f );
inline constexpr Vec3 Vec3::V_Right( 1.0f, 0.0f, 0.0f );
inline constexpr Vec3 Vec3::V_Left( -1.0f, 0.0f, 0.0f );
inline constexpr Vec3 Vec3::V_Up( 0.0f, 1.0f, 0.0f );
inline constexpr Vec3 Vec3::V_Down( 0.0f, -1.0f, 0.0f );
inline constexpr Vec3 Vec3::V_Front( 0.0f, 0.0f, -1.0f );
inline constexpr Vec3 Vec3::V_Back( 0.0f, 0.0f, 1.0f );

struct Vec4
{
	Vec4() = default;
	constexpr explicit Vec4( float _x, float _y, float _z, float _w )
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

	// Note: Asserts s isn't 0
	Vec4  operator/( const Scalar& s ) const;
	Vec4& operator/=( const Scalar& s );

	// Note: 0 is x, 1 is y and so on
	float&       operator[]( int i ) { return ( &x )[i]; }
	const float& operator[]( int i ) const { return ( &x )[i]; }

	static const Vec4 V_Zero;
	static const Vec4 V_One;

	float x = 0.0f;
	float y = 0.0f;
	float z = 0.0f;
	float w = 0.0f;

	float Length() const;
	float LengthSq() const;

	// Note: Between two points
	float Distance( const Vec4& other ) const;
	float DistanceSq( const Vec4& other ) const;

	float Dot( const Vec4& other ) const;

	// Note: Of x, y and z, w is 0
	Vec4 Cross( const Vec4& other ) const;

	// Note: Asserts the length isn't 0
	void Normalize();

	// Note: Exactly, every component 0
	bool IsZero() const;
};

inline constexpr Vec4 Vec4::V_Zero = Vec4();
inline constexpr Vec4 Vec4::V_One( 1.0f, 1.0f, 1.0f, 1.0f );
