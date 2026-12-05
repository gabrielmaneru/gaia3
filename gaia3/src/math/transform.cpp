#include "transform.h"

#include <core/log.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>

#include <math.h>

const Transform Transform::V_Identity = Transform();

Transform Transform::operator*( const Transform& rhs ) const
{
	Transform result( *this );
	return result *= rhs;
}

Transform& Transform::operator*=( const Transform& rhs )
{
	const Transform lhs( *this );

	const Quat lhsRotation = lhs.rotation.Normalized();
	const Vec3 scaledPos   = lhs.scale * rhs.position;
	const Vec3 rotatedPos  = lhsRotation.Rotate( scaledPos );

	position = lhs.position + rotatedPos;
	rotation = ( lhs.rotation * rhs.rotation ).Normalized();
	scale    = lhs.scale * rhs.scale;

	return *this;
}

bool Transform::IsInvertible() const
{
	return fabsf( scale.x ) > eps_6 && fabsf( scale.y ) > eps_6 && fabsf( scale.z ) > eps_6;
}

bool Transform::IsIdentity() const
{
	return position == Vec3::V_Zero && rotation == Quat() && scale == Vec3::V_One;
}

Transform Transform::Inverse() const
{
	GAIA_ASSERT( IsInvertible() );

	const Quat inverseRotation = rotation.Normalized().Inverse();
	const Vec3 inverseScale( 1.0f / scale.x, 1.0f / scale.y, 1.0f / scale.z );
	const Vec3 inversePosition = inverseScale * inverseRotation.Rotate( -position );

	return Transform( inversePosition, inverseRotation, inverseScale );
}

Transform Transform::FromMatrix44( const Matrix44& matrix )
{
	Vec3 columns[3] = { Vec3( matrix.col[0] ), Vec3( matrix.col[1] ), Vec3( matrix.col[2] ) };
	Vec3 scale( sqrtf( columns[0].LengthSq() ), sqrtf( columns[1].LengthSq() ), sqrtf( columns[2].LengthSq() ) );
	if( Dot( Cross( columns[0], columns[1] ), columns[2] ) < 0.0f )
	{
		scale.x = -scale.x;
	}

	for( int i = 0; i < 3; ++i )
	{
		const float length = i == 0 ? scale.x : ( i == 1 ? scale.y : scale.z );
		columns[i]         = fabsf( length ) > eps_6 ? columns[i] * Scalar( 1.0f / length ) : Vec3::V_Zero;
	}

	return Transform( Vec3( matrix.col[3] ), QuatFromMatrix33( Matrix33( columns[0], columns[1], columns[2] ) ).Normalized(), scale );
}

Matrix44 Transform::ToMatrix44() const
{
	const Quat q = rotation.Normalized();

	const float xx = q.x * q.x;
	const float yy = q.y * q.y;
	const float zz = q.z * q.z;
	const float xy = q.x * q.y;
	const float xz = q.x * q.z;
	const float yz = q.y * q.z;
	const float wx = q.w * q.x;
	const float wy = q.w * q.y;
	const float wz = q.w * q.z;

	Vec3 col0( 1.0f - 2.0f * ( yy + zz ),
	           2.0f * ( xy + wz ),
	           2.0f * ( xz - wy ) );
	Vec3 col1( 2.0f * ( xy - wz ),
	           1.0f - 2.0f * ( xx + zz ),
	           2.0f * ( yz + wx ) );
	Vec3 col2( 2.0f * ( xz + wy ),
	           2.0f * ( yz - wx ),
	           1.0f - 2.0f * ( xx + yy ) );

	col0 *= Scalar( scale.x );
	col1 *= Scalar( scale.y );
	col2 *= Scalar( scale.z );

	return Matrix44( Vec4( col0, 0.0f ),
	                 Vec4( col1, 0.0f ),
	                 Vec4( col2, 0.0f ),
	                 Vec4( position, 1.0f ) );
}
