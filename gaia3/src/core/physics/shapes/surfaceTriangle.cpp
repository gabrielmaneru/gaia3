#include "surfaceTriangle.h"

#include <core/math/mathHelpers.h>

SurfaceEdge SurfaceTriangle::GetFarthestEdge( const Vec3& direction ) const
{
	const float along[3]  = { triangle.a.Dot( direction ), triangle.b.Dot( direction ), triangle.c.Dot( direction ) };
	const float tolerance = 0.001f * Max( triangle.a.Distance( triangle.b ), triangle.a.Distance( triangle.c ) );
	const float farthest  = Max( along[0], Max( along[1], along[2] ) ) - tolerance;

	u32 farthestCorner = 0;
	for( u32 corner = 0; corner < 3; ++corner )
	{
		if( along[corner] >= farthest && along[( corner + 1 ) % 3] >= farthest )
			return edges[corner];

		farthestCorner = along[corner] >= farthest ? corner : farthestCorner;
	}

	const SurfaceEdge after  = edges[farthestCorner];
	const SurfaceEdge before = edges[( farthestCorner + 2 ) % 3];
	return after == SurfaceEdge::Convex || before == SurfaceEdge::Convex ? SurfaceEdge::Convex : after;
}
