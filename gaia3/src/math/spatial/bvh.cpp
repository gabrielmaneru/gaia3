#include "bvh.h"

#include <math/mathHelpers.h>

#include <math.h>

namespace
{
// Note: What GetInverseDirection gives an axis the ray doesn't move along, and how RaycastBounds knows it
constexpr float kHugeInverse = 1e20f;

} // namespace

float Bvh::GetSurfaceArea( const BoundingBox& box )
{
	if( box.IsEmpty() )
		return 0.0f;

	const Vec3 size = box.GetSize();
	return 2.0f * ( size.x * size.y + size.y * size.z + size.z * size.x );
}

Vec3 Bvh::GetInverseDirection( const Vec3& direction )
{
	Vec3 inverse;
	for( int axis = 0; axis < 3; ++axis )
	{
		inverse[axis] = fabsf( direction[axis] ) > 1.0f / kHugeInverse ? 1.0f / direction[axis] : kHugeInverse;
	}
	return inverse;
}

bool Bvh::RaycastBounds( const Vec3& origin, const Vec3& inverseDirection, const BoundingBox& box, float maxDistance, float& outEntry )
{
	float entry = 0.0f;
	float exit  = maxDistance;
	for( int axis = 0; axis < 3; ++axis )
	{
		// Note: Moving along this axis's faces, inside the slab the whole way or never. Its times would be 0 on a face
		// and cut the ray short
		if( fabsf( inverseDirection[axis] ) >= kHugeInverse )
		{
			if( origin[axis] < box.min[axis] || origin[axis] > box.max[axis] )
				return false;
			continue;
		}

		const float a = ( box.min[axis] - origin[axis] ) * inverseDirection[axis];
		const float b = ( box.max[axis] - origin[axis] ) * inverseDirection[axis];
		entry         = Max( entry, Min( a, b ) );
		exit          = Min( exit, Max( a, b ) );
		if( entry > exit )
			return false;
	}
	outEntry = entry;
	return true;
}

bool Bvh::BoundsOverlap( const BoundingBox& first, const BoundingBox& second )
{
	return first.min.x <= second.max.x && second.min.x <= first.max.x && first.min.y <= second.max.y && second.min.y <= first.max.y
	       && first.min.z <= second.max.z && second.min.z <= first.max.z;
}
