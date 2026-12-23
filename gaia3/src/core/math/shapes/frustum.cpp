#include "frustum.h"

#include <core/math/matrixTransforms.h>
#include <core/math/topology/box.h>
#include <core/system/log.h>

Frustum::Frustum( const Matrix44& viewProjection )
{
	// Note: A point is inside when -w <= x <= w, and the same for y and z, so each bound is a row plus or minus the
	// last row. With the row as normal and w, Dot( normal, p ) + w >= 0 inside
	const Vec4 last = viewProjection.GetRow( 3 );
	for( u32 i = 0; i < kPlaneCount; ++i )
	{
		const Vec4 row   = viewProjection.GetRow( static_cast<int>( i / 2 ) );
		const Vec4 bound = i % 2 == 0 ? last + row : last - row;
		planes[i]        = Plane( Vec3( bound ), -bound.w );
	}

	GAIA_ASSERT( viewProjection.IsInvertible() );
	if( !viewProjection.IsInvertible() )
		return;

	const Matrix44 inverse = Inverse( viewProjection );
	BoxTopology::GetVertices( -Vec3::V_One, Vec3::V_One, corners );
	for( Vec3& corner : corners )
	{
		const Vec4 point = inverse * Vec4( corner, 1.0f );
		corner           = Vec3( point ) / Scalar( point.w );
	}
}

Frustum Frustum::Transformed( const Matrix44& matrix ) const
{
	Frustum transformed = *this;
	for( u32 i = 0; i < kPlaneCount; ++i )
	{
		transformed.planes[i] = planes[i].Transformed( matrix );
	}
	for( u32 i = 0; i < kCornerCount; ++i )
	{
		transformed.corners[i] = TransformPoint( matrix, corners[i] );
	}
	return transformed;
}
