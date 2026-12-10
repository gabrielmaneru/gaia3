#include "vector.h"

#include <core/log.h>
#include <math/mathHelpers.h>

#include <math.h>

/// Vec2
const Vec2 Vec2::V_Zero = Vec2();
const Vec2 Vec2::V_One( 1.0f, 1.0f );
const Vec2 Vec2::V_Right( 1.0f, 0.0f );
const Vec2 Vec2::V_Left( -1.0f, 0.0f );
const Vec2 Vec2::V_Up( 0.0f, 1.0f );
const Vec2 Vec2::V_Down( 0.0f, -1.0f );

Vec2 Vec2::operator-() const
{
	return Vec2( -x, -y );
}

bool Vec2::operator==( const Vec2& rhs ) const
{
	return x == rhs.x && y == rhs.y;
}

bool Vec2::operator!=( const Vec2& rhs ) const
{
	return !( *this == rhs );
}

Vec2 Vec2::operator+( const Vec2& rhs ) const
{
	Vec2 result( *this );
	return result += rhs;
}

Vec2& Vec2::operator+=( const Vec2& rhs )
{
	x += rhs.x;
	y += rhs.y;
	return *this;
}

Vec2 Vec2::operator-( const Vec2& rhs ) const
{
	Vec2 result( *this );
	return result -= rhs;
}

Vec2& Vec2::operator-=( const Vec2& rhs )
{
	x -= rhs.x;
	y -= rhs.y;
	return *this;
}

Vec2 Vec2::operator*( const Vec2& rhs ) const
{
	Vec2 result( *this );
	return result *= rhs;
}

Vec2& Vec2::operator*=( const Vec2& rhs )
{
	x *= rhs.x;
	y *= rhs.y;
	return *this;
}

Vec2 Vec2::operator*( const Scalar& s ) const
{
	Vec2 result( *this );
	return result *= s;
}

Vec2& Vec2::operator*=( const Scalar& s )
{
	x *= s;
	y *= s;
	return *this;
}

Vec2 Vec2::operator/( const Scalar& s ) const
{
	Vec2 result( *this );
	return result /= s;
}

Vec2& Vec2::operator/=( const Scalar& s )
{
	GAIA_ASSERT( s != 0.0f );

	x /= s;
	y /= s;
	return *this;
}

float Vec2::Length() const
{
	return sqrtf( LengthSq() );
}

float Vec2::LengthSq() const
{
	return ( x * x ) + ( y * y );
}

float Vec2::Distance( const Vec2& other ) const
{
	return ( other - *this ).Length();
}

float Vec2::DistanceSq( const Vec2& other ) const
{
	return ( other - *this ).LengthSq();
}

float Vec2::Dot( const Vec2& other ) const
{
	return ( x * other.x ) + ( y * other.y );
}

float Vec2::Cross( const Vec2& other ) const
{
	return x * other.y - y * other.x;
}

void Vec2::Normalize()
{
	const float lengthSq = LengthSq();
	GAIA_ASSERT( lengthSq > 0.0f );

	const Scalar invLength( 1.0f / sqrtf( lengthSq ) );
	*this *= invLength;
}

bool Vec2::IsZero() const
{
	return *this == V_Zero;
}

/// Vec3
const Vec3 Vec3::V_Zero = Vec3();
const Vec3 Vec3::V_One( 1.0f, 1.0f, 1.0f );
const Vec3 Vec3::V_Right( 1.0f, 0.0f, 0.0f );
const Vec3 Vec3::V_Left( -1.0f, 0.0f, 0.0f );
const Vec3 Vec3::V_Up( 0.0f, 1.0f, 0.0f );
const Vec3 Vec3::V_Down( 0.0f, -1.0f, 0.0f );
const Vec3 Vec3::V_Front( 0.0f, 0.0f, -1.0f );
const Vec3 Vec3::V_Back( 0.0f, 0.0f, 1.0f );

Vec3::Vec3( const Vec2& _v, float _z )
    : x( _v.x ), y( _v.y ), z( _z )
{
}

Vec3::Vec3( const Vec4& _v )
    : x( _v.x ), y( _v.y ), z( _v.z )
{
}

Vec3 Vec3::operator-() const
{
	return Vec3( -x, -y, -z );
}

bool Vec3::operator==( const Vec3& rhs ) const
{
	return x == rhs.x && y == rhs.y && z == rhs.z;
}

bool Vec3::operator!=( const Vec3& rhs ) const
{
	return !( *this == rhs );
}

Vec3 Vec3::operator+( const Vec3& rhs ) const
{
	Vec3 result( *this );
	return result += rhs;
}

Vec3& Vec3::operator+=( const Vec3& rhs )
{
	x += rhs.x;
	y += rhs.y;
	z += rhs.z;
	return *this;
}

Vec3 Vec3::operator-( const Vec3& rhs ) const
{
	Vec3 result( *this );
	return result -= rhs;
}

Vec3& Vec3::operator-=( const Vec3& rhs )
{
	x -= rhs.x;
	y -= rhs.y;
	z -= rhs.z;
	return *this;
}

Vec3 Vec3::operator*( const Vec3& rhs ) const
{
	Vec3 result( *this );
	return result *= rhs;
}

Vec3& Vec3::operator*=( const Vec3& rhs )
{
	x *= rhs.x;
	y *= rhs.y;
	z *= rhs.z;
	return *this;
}

Vec3 Vec3::operator*( const Scalar& s ) const
{
	Vec3 result( *this );
	return result *= s;
}

Vec3& Vec3::operator*=( const Scalar& s )
{
	x *= s;
	y *= s;
	z *= s;
	return *this;
}

Vec3 Vec3::operator/( const Scalar& s ) const
{
	Vec3 result( *this );
	return result /= s;
}

Vec3& Vec3::operator/=( const Scalar& s )
{
	GAIA_ASSERT( s != 0.0f );

	x /= s;
	y /= s;
	z /= s;
	return *this;
}

float Vec3::Length() const
{
	return sqrtf( LengthSq() );
}

float Vec3::LengthSq() const
{
	return ( x * x ) + ( y * y ) + ( z * z );
}

float Vec3::Distance( const Vec3& other ) const
{
	return ( other - *this ).Length();
}

float Vec3::DistanceSq( const Vec3& other ) const
{
	return ( other - *this ).LengthSq();
}

float Vec3::Dot( const Vec3& other ) const
{
	return ( x * other.x ) + ( y * other.y ) + ( z * other.z );
}

Vec3 Vec3::Cross( const Vec3& other ) const
{
	return Vec3( y * other.z - z * other.y,
	             z * other.x - x * other.z,
	             x * other.y - y * other.x );
}

void Vec3::Normalize()
{
	const float lengthSq = LengthSq();
	GAIA_ASSERT( lengthSq > 0.0f );

	const Scalar invLength( 1.0f / sqrtf( lengthSq ) );
	*this *= invLength;
}

bool Vec3::IsZero() const
{
	return *this == V_Zero;
}

/// Vec4
const Vec4 Vec4::V_Zero = Vec4();
const Vec4 Vec4::V_One( 1.0f, 1.0f, 1.0f, 1.0f );

Vec4::Vec4( const Vec2& _v, float _z, float _w )
    : x( _v.x ), y( _v.y ), z( _z ), w( _w ) {}

Vec4::Vec4( const Vec3& _v, float _w )
    : x( _v.x ), y( _v.y ), z( _v.z ), w( _w ) {}

Vec4 Vec4::operator-() const
{
	return Vec4( -x, -y, -z, -w );
}

bool Vec4::operator==( const Vec4& rhs ) const
{
	return x == rhs.x && y == rhs.y && z == rhs.z && w == rhs.w;
}

bool Vec4::operator!=( const Vec4& rhs ) const
{
	return !( *this == rhs );
}

Vec4 Vec4::operator+( const Vec4& rhs ) const
{
	Vec4 result( *this );
	return result += rhs;
}

Vec4& Vec4::operator+=( const Vec4& rhs )
{
	x += rhs.x;
	y += rhs.y;
	z += rhs.z;
	w += rhs.w;
	return *this;
}

Vec4 Vec4::operator-( const Vec4& rhs ) const
{
	Vec4 result( *this );
	return result -= rhs;
}

Vec4& Vec4::operator-=( const Vec4& rhs )
{
	x -= rhs.x;
	y -= rhs.y;
	z -= rhs.z;
	w -= rhs.w;
	return *this;
}

Vec4 Vec4::operator*( const Vec4& rhs ) const
{
	Vec4 result( *this );
	return result *= rhs;
}

Vec4& Vec4::operator*=( const Vec4& rhs )
{
	x *= rhs.x;
	y *= rhs.y;
	z *= rhs.z;
	w *= rhs.w;
	return *this;
}

Vec4 Vec4::operator*( const Scalar& s ) const
{
	Vec4 result( *this );
	return result *= s;
}

Vec4& Vec4::operator*=( const Scalar& s )
{
	x *= s;
	y *= s;
	z *= s;
	w *= s;
	return *this;
}

Vec4 Vec4::operator/( const Scalar& s ) const
{
	Vec4 result( *this );
	return result /= s;
}

Vec4& Vec4::operator/=( const Scalar& s )
{
	GAIA_ASSERT( s != 0.0f );

	x /= s;
	y /= s;
	z /= s;
	w /= s;
	return *this;
}

float Vec4::Length() const
{
	return sqrtf( LengthSq() );
}

float Vec4::LengthSq() const
{
	return ( x * x ) + ( y * y ) + ( z * z ) + ( w * w );
}

float Vec4::Distance( const Vec4& other ) const
{
	return ( other - *this ).Length();
}

float Vec4::DistanceSq( const Vec4& other ) const
{
	return ( other - *this ).LengthSq();
}

float Vec4::Dot( const Vec4& other ) const
{
	return ( x * other.x ) + ( y * other.y ) + ( z * other.z ) + ( w * other.w );
}

Vec4 Vec4::Cross( const Vec4& other ) const
{
	return Vec4( y * other.z - z * other.y,
	             z * other.x - x * other.z,
	             x * other.y - y * other.x,
	             0.0f );
}

void Vec4::Normalize()
{
	const float lengthSq = LengthSq();
	GAIA_ASSERT( lengthSq > 0.0f );

	const Scalar invLength( 1.0f / sqrtf( lengthSq ) );
	*this *= invLength;
}

bool Vec4::IsZero() const
{
	return *this == V_Zero;
}
