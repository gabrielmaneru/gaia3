#include "conversions.h"

#include <math/mathDefines.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>

#include <math.h>

namespace
{
// Note: 0 for X, 1 for Y and 2 for Z
Matrix44 MakeAxisRotation( int axis, float degrees )
{
	const float c = cosf( ToRadians( degrees ) );
	const float s = sinf( ToRadians( degrees ) );
	const int   a = ( axis + 1 ) % 3;
	const int   b = ( axis + 2 ) % 3;

	Matrix44 matrix;
	matrix[a][a] = c;
	matrix[a][b] = s;
	matrix[b][a] = -s;
	matrix[b][b] = c;
	return matrix;
}

const int* GetOrderAxes( EulerOrder order )
{
	static constexpr int kAxesByOrder[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 2, 0 }, { 1, 0, 2 }, { 2, 0, 1 }, { 2, 1, 0 } };
	const u8             index              = static_cast<u8>( order );
	return kAxesByOrder[index < 6 ? index : 0];
}
} // namespace

ScaledTransform GetScaledTransformFromMatrix44( const Matrix44& matrix )
{
	Vec3 columns[3] = { Vec3( matrix.col[0] ), Vec3( matrix.col[1] ), Vec3( matrix.col[2] ) };
	Vec3 scale( columns[0].Length(), columns[1].Length(), columns[2].Length() );
	if( Dot( Cross( columns[0], columns[1] ), columns[2] ) < 0.0f )
	{
		scale.x = -scale.x;
	}

	for( int i = 0; i < 3; ++i )
	{
		const float length = i == 0 ? scale.x : ( i == 1 ? scale.y : scale.z );
		columns[i]         = fabsf( length ) > eps_6 ? columns[i] * Scalar( 1.0f / length ) : Vec3::V_Zero;
	}

	return ScaledTransform( Vec3( matrix.col[3] ), GetQuatFromMatrix33( Matrix33( columns[0], columns[1], columns[2] ) ), scale );
}

Matrix44 GetMatrix44FromScaledTransform( const ScaledTransform& transform )
{
	const Matrix33 rotation = GetMatrix33FromQuat( transform.rotation );
	return Matrix44( Vec4( rotation.col[0] * Scalar( transform.scale.x ), 0.0f ),
	                 Vec4( rotation.col[1] * Scalar( transform.scale.y ), 0.0f ),
	                 Vec4( rotation.col[2] * Scalar( transform.scale.z ), 0.0f ),
	                 Vec4( transform.position, 1.0f ) );
}

Quat GetQuatFromMatrix33( const Matrix33& m )
{
	const float trace = m.m00 + m.m11 + m.m22;

	Quat q;
	if( trace > 0.0f )
	{
		const float s = sqrtf( trace + 1.0f ) * 2.0f;
		q.w           = 0.25f * s;
		q.x           = ( m.m21 - m.m12 ) / s;
		q.y           = ( m.m02 - m.m20 ) / s;
		q.z           = ( m.m10 - m.m01 ) / s;
	}
	else if( m.m00 > m.m11 && m.m00 > m.m22 )
	{
		const float s = sqrtf( 1.0f + m.m00 - m.m11 - m.m22 ) * 2.0f;
		q.w           = ( m.m21 - m.m12 ) / s;
		q.x           = 0.25f * s;
		q.y           = ( m.m01 + m.m10 ) / s;
		q.z           = ( m.m02 + m.m20 ) / s;
	}
	else if( m.m11 > m.m22 )
	{
		const float s = sqrtf( 1.0f + m.m11 - m.m00 - m.m22 ) * 2.0f;
		q.w           = ( m.m02 - m.m20 ) / s;
		q.x           = ( m.m01 + m.m10 ) / s;
		q.y           = 0.25f * s;
		q.z           = ( m.m12 + m.m21 ) / s;
	}
	else
	{
		const float s = sqrtf( 1.0f + m.m22 - m.m00 - m.m11 ) * 2.0f;
		q.w           = ( m.m10 - m.m01 ) / s;
		q.x           = ( m.m02 + m.m20 ) / s;
		q.y           = ( m.m12 + m.m21 ) / s;
		q.z           = 0.25f * s;
	}

	return Normalize( q );
}

Matrix33 GetMatrix33FromQuat( const Quat& rotation )
{
	const Quat q = Normalize( rotation );

	const float xx = q.x * q.x;
	const float yy = q.y * q.y;
	const float zz = q.z * q.z;
	const float xy = q.x * q.y;
	const float xz = q.x * q.z;
	const float yz = q.y * q.z;
	const float wx = q.w * q.x;
	const float wy = q.w * q.y;
	const float wz = q.w * q.z;

	return Matrix33( Vec3( 1.0f - 2.0f * ( yy + zz ), 2.0f * ( xy + wz ), 2.0f * ( xz - wy ) ),
	                 Vec3( 2.0f * ( xy - wz ), 1.0f - 2.0f * ( xx + zz ), 2.0f * ( yz + wx ) ),
	                 Vec3( 2.0f * ( xz + wy ), 2.0f * ( yz - wx ), 1.0f - 2.0f * ( xx + yy ) ) );
}

Quat GetQuatFromEuler( const Vec3& degrees, EulerOrder order )
{
	const int* axes = GetOrderAxes( order );

	Quat rotation;
	for( int i = 0; i < 3; ++i )
	{
		Vec3 radians;
		radians[axes[i]] = ToRadians( degrees[axes[i]] );
		rotation         = GetQuatFromRotationVector( radians ) * rotation;
	}
	return Normalize( rotation );
}

Vec3 GetEulerFromQuat( const Quat& rotation, EulerOrder order )
{
	return GetEulerFromMatrix44( Matrix44( GetMatrix33FromQuat( rotation ) ), order );
}

Matrix44 GetMatrix44FromEuler( const Vec3& degrees, EulerOrder order )
{
	const int* axes = GetOrderAxes( order );

	Matrix44 matrix;
	for( int i = 0; i < 3; ++i )
	{
		matrix = MakeAxisRotation( axes[i], degrees[axes[i]] ) * matrix;
	}
	return matrix;
}

Vec3 GetEulerFromMatrix44( const Matrix44& rotation, EulerOrder order )
{
	// Note: The matrix is Rk * Rj * Ri, odd shuffles of XYZ flip the signs
	const int*  axes = GetOrderAxes( order );
	const int   i    = axes[0];
	const int   j    = axes[1];
	const int   k    = axes[2];
	const float sign = ( j == ( i + 1 ) % 3 ) ? 1.0f : -1.0f;

	const float sinMiddle = Clamp( -sign * rotation.Get( i, k ), -1.0f, 1.0f );
	float       first     = 0.0f;
	float       last      = 0.0f;
	if( fabsf( sinMiddle ) < 0.99999f )
	{
		first = atan2f( sign * rotation.Get( j, k ), rotation.Get( k, k ) );
		last  = atan2f( sign * rotation.Get( i, j ), rotation.Get( i, i ) );
	}
	else
	{
		last = atan2f( -sign * rotation.Get( j, i ), rotation.Get( j, j ) );
	}

	float angles[3] = {};
	angles[i]       = ToDegrees( first );
	angles[j]       = ToDegrees( asinf( sinMiddle ) );
	angles[k]       = ToDegrees( last );

	// Note: Adding zero turns -0 into 0, which an unturned axis would show
	return Vec3( angles[0] + 0.0f, angles[1] + 0.0f, angles[2] + 0.0f );
}

Quat GetQuatFromRotationVector( const Vec3& radians )
{
	const float angle = radians.Length();

	// Note: What sin( angle / 2 ) / angle tends to near 0
	const float scale = angle > eps_6 ? sinf( angle * 0.5f ) / angle : 0.5f;
	return Quat( radians.x * scale, radians.y * scale, radians.z * scale, cosf( angle * 0.5f ) );
}
