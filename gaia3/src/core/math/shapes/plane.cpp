#include "plane.h"

#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

Plane::Plane( const Vec3& _normal, float _distance )
{
	const float length = _normal.Length();
	GAIA_ASSERT( length > 0.0f );
	if( length > 0.0f )
	{
		normal   = _normal / Scalar( length );
		distance = _distance / length;
	}
}

Plane Plane::FromPoints( const Vec3& a, const Vec3& b, const Vec3& c )
{
	return FromPointAndNormal( a, Cross( b - a, c - a ) );
}

Plane Plane::Transformed( const Matrix44& matrix ) const
{
	// Note: Normals turn with the inverse transpose, so the plane stays flat against its moved points
	Matrix33   normalMatrix;
	const bool bFlattens = !GetNormalMatrix( matrix, normalMatrix );
	GAIA_ASSERT( !bFlattens );
	if( bFlattens )
		return *this;

	return FromPointAndNormal( TransformPoint( matrix, normal * Scalar( distance ) ), normalMatrix * normal );
}
