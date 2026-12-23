#include "orientedBox.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <math.h>

OrientedBox::OrientedBox( const BoundingBox& box )
{
	if( box.IsEmpty() )
		return;

	center   = box.GetCenter();
	halfSize = box.GetSize() * Scalar( 0.5f );
}

float OrientedBox::GetReach( const Vec3& direction ) const
{
	return halfSize.x * fabsf( axes[0].Dot( direction ) ) + halfSize.y * fabsf( axes[1].Dot( direction ) ) + halfSize.z * fabsf( axes[2].Dot( direction ) );
}

void OrientedBox::GetCorners( Vec3 outCorners[kCornerCount] ) const
{
	BoxTopology::GetVertices( -halfSize, halfSize, outCorners );
	for( u32 i = 0; i < kCornerCount; ++i )
	{
		outCorners[i] = center + axes * outCorners[i];
	}
}

OrientedBox OrientedBox::Transformed( const Matrix44& matrix ) const
{
	GAIA_ASSERT( matrix.IsInvertible() );
	if( !matrix.IsInvertible() )
		return *this;

	// Note: The new axes follow the moved x and y, set at right angles again, and the size is measured around the
	// moved corners, which stay even around the moved center
	const Vec3 x = Normalize( TransformDirection( matrix, axes.col[0] ) );
	const Vec3 y = Normalize( TransformDirection( matrix, axes.col[1] ) - x * Scalar( x.Dot( TransformDirection( matrix, axes.col[1] ) ) ) );

	OrientedBox transformed( TransformPoint( matrix, center ), Matrix33( x, y, Cross( x, y ) ), Vec3::V_Zero );

	Vec3 corners[kCornerCount];
	GetCorners( corners );
	for( const Vec3& corner : corners )
	{
		const Vec3 offset = TransformPoint( matrix, corner ) - transformed.center;
		for( int axis = 0; axis < 3; ++axis )
		{
			transformed.halfSize[axis] = Max( transformed.halfSize[axis], fabsf( offset.Dot( transformed.axes.col[axis] ) ) );
		}
	}
	return transformed;
}

OrientedBox OrientedBox::Transformed( const RigidTransform& transform ) const
{
	return OrientedBox( TransformPoint( transform, center ), GetMatrix33FromQuat( transform.rotation ) * axes, halfSize );
}
