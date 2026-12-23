#include "capsule.h"

#include <core/math/matrixTransforms.h>

Capsule Capsule::Transformed( const Matrix44& matrix ) const
{
	return Capsule( segment.Transformed( matrix ), radius * GetMaxScale( matrix ) );
}

Capsule Capsule::Transformed( const RigidTransform& transform ) const
{
	return Capsule( segment.Transformed( transform ), radius );
}
