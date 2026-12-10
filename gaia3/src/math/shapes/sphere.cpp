#include "sphere.h"

#include <math/matrixTransforms.h>

Sphere Sphere::Transformed( const Matrix44& matrix ) const
{
	return Sphere( TransformPoint( matrix, center ), radius * GetMaxScale( matrix ) );
}
