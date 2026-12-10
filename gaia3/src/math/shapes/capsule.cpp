#include "capsule.h"

#include <math/matrixTransforms.h>

Capsule Capsule::Transformed( const Matrix44& matrix ) const
{
	return Capsule( segment.Transformed( matrix ), radius * GetMaxScale( matrix ) );
}
