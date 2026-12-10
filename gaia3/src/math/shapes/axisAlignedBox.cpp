#include "axisAlignedBox.h"

#include <math/matrixTransforms.h>
#include <math/topology/box.h>

#include <math.h>

AxisAlignedBox::AxisAlignedBox( const BoundingBox& box )
{
	if( box.IsEmpty() )
		return;

	center   = box.GetCenter();
	halfSize = box.GetSize() * Scalar( 0.5f );
}

void AxisAlignedBox::GetCorners( Vec3 outCorners[kCornerCount] ) const
{
	BoxTopology::GetVertices( GetMin(), GetMax(), outCorners );
}

AxisAlignedBox AxisAlignedBox::Transformed( const Matrix44& matrix ) const
{
	// Note: Each new half size is how far the old half sizes reach along that world axis, the row's absolute values
	// times them (Arvo's method)
	AxisAlignedBox transformed( TransformPoint( matrix, center ), Vec3::V_Zero );
	for( int axis = 0; axis < 3; ++axis )
	{
		const Vec4 row                     = matrix.GetRow( axis );
		transformed.halfSize[axis] = fabsf( row.x ) * halfSize.x + fabsf( row.y ) * halfSize.y + fabsf( row.z ) * halfSize.z;
	}
	return transformed;
}
