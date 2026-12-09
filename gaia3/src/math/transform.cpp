#include "transform.h"

#include <core/log.h>
#include <math/mathDefines.h>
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

	const Quat lhsRotation = Normalize( lhs.rotation );
	const Vec3 scaledPos   = lhs.scale * rhs.position;
	const Vec3 rotatedPos  = lhsRotation.Rotate( scaledPos );

	position = lhs.position + rotatedPos;
	rotation = Normalize( lhs.rotation * rhs.rotation );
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
