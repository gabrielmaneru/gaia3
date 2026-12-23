#include "matrix.h"

#include <core/math/mathDefines.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <math.h>
#include <utility>

Matrix33::Matrix33( const Matrix44& m44 )
    : Matrix33( Vec3( m44.col[0] ), Vec3( m44.col[1] ), Vec3( m44.col[2] ) )
{
}

Matrix33 Matrix33::operator*( const Matrix33& rhs ) const
{
	Matrix33 result( *this );
	return result *= rhs;
}

Matrix33& Matrix33::operator*=( const Matrix33& rhs )
{
	const Matrix33 lhs( *this );

	const Vec3 row0 = lhs.GetRow( 0 );
	const Vec3 row1 = lhs.GetRow( 1 );
	const Vec3 row2 = lhs.GetRow( 2 );

	m00 = Dot( row0, rhs.col[0] );
	m01 = Dot( row0, rhs.col[1] );
	m02 = Dot( row0, rhs.col[2] );

	m10 = Dot( row1, rhs.col[0] );
	m11 = Dot( row1, rhs.col[1] );
	m12 = Dot( row1, rhs.col[2] );

	m20 = Dot( row2, rhs.col[0] );
	m21 = Dot( row2, rhs.col[1] );
	m22 = Dot( row2, rhs.col[2] );

	return *this;
}

Matrix33 Matrix33::operator*( const Scalar& s ) const
{
	Matrix33 result( *this );
	return result *= s;
}

Matrix33& Matrix33::operator*=( const Scalar& s )
{
	col[0] *= s;
	col[1] *= s;
	col[2] *= s;
	return *this;
}

Vec3 Matrix33::operator*( const Vec3& v ) const
{
	return Vec3( m00 * v.x + m01 * v.y + m02 * v.z,
	             m10 * v.x + m11 * v.y + m12 * v.z,
	             m20 * v.x + m21 * v.y + m22 * v.z );
}

void Matrix33::SetRow( int row, const Vec3& v )
{
	switch( row )
	{
	case 0:
		m00 = v.x;
		m01 = v.y;
		m02 = v.z;
		break;
	case 1:
		m10 = v.x;
		m11 = v.y;
		m12 = v.z;
		break;
	case 2:
		m20 = v.x;
		m21 = v.y;
		m22 = v.z;
		break;
	default:
		GAIA_ASSERT( false );
		break;
	}
}

Vec3 Matrix33::GetRow( int row ) const
{
	switch( row )
	{
	case 0:
		return Vec3( m00, m01, m02 );
	case 1:
		return Vec3( m10, m11, m12 );
	case 2:
		return Vec3( m20, m21, m22 );
	default:
		GAIA_ASSERT( false );
		break;
	}

	return Vec3::V_Zero;
}

float Matrix33::Get( int column, int row ) const
{
	return col[column][row];
}

void Matrix33::Set( int column, int row, float value )
{
	col[column][row] = value;
}

float Matrix33::Determinant() const
{
	const float c00 = m11 * m22 - m12 * m21;
	const float c01 = m12 * m20 - m10 * m22;
	const float c02 = m10 * m21 - m11 * m20;
	return m00 * c00 + m01 * c01 + m02 * c02;
}

bool Matrix33::IsInvertible() const
{
	return fabsf( Determinant() ) > eps_18;
}

void Matrix33::Transpose()
{
	std::swap( m01, m10 );
	std::swap( m02, m20 );
	std::swap( m12, m21 );
}

Matrix44 Matrix44::operator*( const Matrix44& rhs ) const
{
	Matrix44 result( *this );
	return result *= rhs;
}

Matrix44& Matrix44::operator*=( const Matrix44& rhs )
{
	const Matrix44 lhs( *this );

	const Vec4 row0 = lhs.GetRow( 0 );
	const Vec4 row1 = lhs.GetRow( 1 );
	const Vec4 row2 = lhs.GetRow( 2 );
	const Vec4 row3 = lhs.GetRow( 3 );

	m00 = Dot( row0, rhs.col[0] );
	m01 = Dot( row0, rhs.col[1] );
	m02 = Dot( row0, rhs.col[2] );
	m03 = Dot( row0, rhs.col[3] );

	m10 = Dot( row1, rhs.col[0] );
	m11 = Dot( row1, rhs.col[1] );
	m12 = Dot( row1, rhs.col[2] );
	m13 = Dot( row1, rhs.col[3] );

	m20 = Dot( row2, rhs.col[0] );
	m21 = Dot( row2, rhs.col[1] );
	m22 = Dot( row2, rhs.col[2] );
	m23 = Dot( row2, rhs.col[3] );

	m30 = Dot( row3, rhs.col[0] );
	m31 = Dot( row3, rhs.col[1] );
	m32 = Dot( row3, rhs.col[2] );
	m33 = Dot( row3, rhs.col[3] );

	return *this;
}

Matrix44 Matrix44::operator*( const Scalar& s ) const
{
	Matrix44 result( *this );
	return result *= s;
}

Matrix44& Matrix44::operator*=( const Scalar& s )
{
	col[0] *= s;
	col[1] *= s;
	col[2] *= s;
	col[3] *= s;
	return *this;
}

Vec4 Matrix44::operator*( const Vec4& v ) const
{
	return Vec4( m00 * v.x + m01 * v.y + m02 * v.z + m03 * v.w,
	             m10 * v.x + m11 * v.y + m12 * v.z + m13 * v.w,
	             m20 * v.x + m21 * v.y + m22 * v.z + m23 * v.w,
	             m30 * v.x + m31 * v.y + m32 * v.z + m33 * v.w );
}

void Matrix44::SetRow( int row, const Vec4& v )
{
	switch( row )
	{
	case 0:
		m00 = v.x;
		m01 = v.y;
		m02 = v.z;
		m03 = v.w;
		break;
	case 1:
		m10 = v.x;
		m11 = v.y;
		m12 = v.z;
		m13 = v.w;
		break;
	case 2:
		m20 = v.x;
		m21 = v.y;
		m22 = v.z;
		m23 = v.w;
		break;
	case 3:
		m30 = v.x;
		m31 = v.y;
		m32 = v.z;
		m33 = v.w;
		break;
	default:
		GAIA_ASSERT( false );
		break;
	}
}

Vec4 Matrix44::GetRow( int row ) const
{
	switch( row )
	{
	case 0:
		return Vec4( m00, m01, m02, m03 );
	case 1:
		return Vec4( m10, m11, m12, m13 );
	case 2:
		return Vec4( m20, m21, m22, m23 );
	case 3:
		return Vec4( m30, m31, m32, m33 );
	default:
		GAIA_ASSERT( false );
		break;
	}

	return Vec4::V_Zero;
}

float Matrix44::Get( int column, int row ) const
{
	return col[column][row];
}

void Matrix44::Set( int column, int row, float value )
{
	col[column][row] = value;
}

bool Matrix44::IsIdentity() const
{
	for( int column = 0; column < 4; ++column )
	{
		if( !( col[column] == V_Identity.col[column] ) )
			return false;
	}
	return true;
}

float Matrix44::Determinant() const
{
	const float c00 = m22 * m33 - m23 * m32;
	const float c04 = m12 * m33 - m13 * m32;
	const float c08 = m12 * m23 - m13 * m22;
	const float c12 = m02 * m33 - m03 * m32;
	const float c16 = m02 * m23 - m03 * m22;
	const float c20 = m02 * m13 - m03 * m12;

	const float inv00( m11 * c00 - m21 * c04 + m31 * c08 );
	const float inv01( m01 * c00 - m21 * c12 + m31 * c16 );
	const float inv02( m01 * c04 - m11 * c12 + m31 * c20 );
	const float inv03( m01 * c08 - m11 * c16 + m21 * c20 );

	return Dot( col[0], Vec4( inv00, -inv01, inv02, -inv03 ) );
}

bool Matrix44::IsInvertible() const
{
	return fabsf( Determinant() ) > eps_24;
}

void Matrix44::Transpose()
{
	std::swap( m01, m10 );
	std::swap( m02, m20 );
	std::swap( m03, m30 );
	std::swap( m12, m21 );
	std::swap( m13, m31 );
	std::swap( m23, m32 );
}
