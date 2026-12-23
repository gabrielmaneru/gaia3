#include "segment.h"

#include <core/math/matrixTransforms.h>

Segment Segment::Transformed( const Matrix44& matrix ) const
{
	return Segment( TransformPoint( matrix, a ), TransformPoint( matrix, b ) );
}

Segment Segment::Transformed( const RigidTransform& transform ) const
{
	return Segment( TransformPoint( transform, a ), TransformPoint( transform, b ) );
}
