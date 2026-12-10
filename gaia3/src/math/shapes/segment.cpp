#include "segment.h"

#include <math/matrixTransforms.h>


Segment Segment::Transformed( const Matrix44& matrix ) const
{
	return Segment( TransformPoint( matrix, a ), TransformPoint( matrix, b ) );
}
