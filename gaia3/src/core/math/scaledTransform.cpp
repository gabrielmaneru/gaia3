#include "scaledTransform.h"

#include <core/math/mathDefines.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/rigidTransform.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <math.h>

ScaledTransform::ScaledTransform( const RigidTransform& transform, const Vec3& _scl )
    : position( transform.position ), rotation( transform.rotation ), scale( _scl ) {}

ScaledTransform ScaledTransform::operator*( const ScaledTransform& rhs ) const
{
	ScaledTransform result( *this );
	return result *= rhs;
}

ScaledTransform& ScaledTransform::operator*=( const ScaledTransform& rhs )
{
	const ScaledTransform lhs( *this );

	const Quat lhsRotation = Normalize( lhs.rotation );
	const Vec3 scaledPos   = lhs.scale * rhs.position;
	const Vec3 rotatedPos  = lhsRotation.Rotate( scaledPos );

	position = lhs.position + rotatedPos;
	rotation = Normalize( lhs.rotation * rhs.rotation );
	scale    = lhs.scale * rhs.scale;

	return *this;
}

bool ScaledTransform::IsInvertible() const
{
	return fabsf( scale.x ) > eps_6 && fabsf( scale.y ) > eps_6 && fabsf( scale.z ) > eps_6;
}

bool ScaledTransform::IsIdentity() const
{
	return position == Vec3::V_Zero && rotation == Quat::V_Identity && scale == Vec3::V_One;
}
