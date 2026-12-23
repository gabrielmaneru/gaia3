#include "sphere.h"

#include <core/math/matrixTransforms.h>

Sphere Sphere::Transformed( const Matrix44& matrix ) const
{
	return Sphere( TransformPoint( matrix, center ), radius * GetMaxScale( matrix ) );
}

Sphere Sphere::Transformed( const RigidTransform& transform ) const
{
	return Sphere( TransformPoint( transform, center ), radius );
}
