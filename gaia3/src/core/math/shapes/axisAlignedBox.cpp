#include "axisAlignedBox.h"

#include <core/math/matrixTransforms.h>
#include <core/math/topology/box.h>

#include <math.h>

AxisAlignedBox::AxisAlignedBox( const BoundingBox& box )
{
	if( box.IsEmpty() )
		return;

	center   = box.GetCenter();
	halfSize = box.GetSize() * Scalar( 0.5f );
}

float AxisAlignedBox::GetReach( const Vec3& direction ) const
{
	return halfSize.x * fabsf( direction.x ) + halfSize.y * fabsf( direction.y ) + halfSize.z * fabsf( direction.z );
}

void AxisAlignedBox::GetCorners( Vec3 outCorners[kCornerCount] ) const
{
	BoxTopology::GetVertices( GetMin(), GetMax(), outCorners );
}

AxisAlignedBox AxisAlignedBox::Transformed( const Matrix44& matrix ) const
{
	// Note: Arvo's method. Each new half size is how far the old box reaches along that row of the matrix, which is the world's axis seen
	// from the box
	AxisAlignedBox transformed( TransformPoint( matrix, center ), Vec3::V_Zero );
	for( int axis = 0; axis < 3; ++axis )
	{
		transformed.halfSize[axis] = GetReach( Vec3( matrix.GetRow( axis ) ) );
	}
	return transformed;
}
