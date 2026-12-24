#include "bvh.h"

#include <core/math/geometry/intersection.h>
#include <core/math/mathHelpers.h>

#include <math.h>

namespace
{
// Note: The value GetInverseDirection gives to an axis along which the ray doesn't move, and that RaycastBounds checks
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
		// Note: The ray doesn't move along this axis, so it is between both faces all the time or never. If it was exactly on a face, its times
		// would cut the ray short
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

template <typename TestNodeFn>
std::vector<u32> Bvh::QueryNodes( TestNodeFn&& testNodeFn, BvhStats* outStats ) const
{
	std::vector<u32> found;
	if( m_Root == kNoNode )
		return found;

	std::vector<u32> stack = { m_Root };
	std::vector<u32> whole;
	while( !stack.empty() )
	{
		const u32 node = stack.back();
		stack.pop_back();
		Count( outStats, IsLeaf( node ) );

		const Overlap overlap = testNodeFn( GetNodeBounds( node ) );
		if( overlap == Overlap::None )
			continue;

		if( IsLeaf( node ) )
		{
			found.push_back( GetHandle( node ) );
		}
		else if( overlap == Overlap::Whole )
		{
			whole.push_back( node );
		}
		else
		{
			stack.push_back( GetChild( node, 0 ) );
			stack.push_back( GetChild( node, 1 ) );
		}
	}

	// Note: Everything under a node that is wholly inside is added without testing it
	while( !whole.empty() )
	{
		const u32 node = whole.back();
		whole.pop_back();
		if( IsLeaf( node ) )
		{
			found.push_back( GetHandle( node ) );
			continue;
		}
		whole.push_back( GetChild( node, 0 ) );
		whole.push_back( GetChild( node, 1 ) );
	}
	return found;
}

std::vector<u32> Bvh::RaycastAll( const Ray& ray, float maxDistance, BvhStats* outStats ) const
{
	const Vec3 inverse    = GetInverseDirection( ray.direction );
	auto       testNodeFn = [&]( const BoundingBox& bounds ) {
		float entry = 0.0f;
		return RaycastBounds( ray.origin, inverse, bounds, maxDistance, entry ) ? Overlap::Some : Overlap::None;
	};
	return QueryNodes( testNodeFn, outStats );
}

std::vector<u32> Bvh::Query( const AxisAlignedBox& box, BvhStats* outStats ) const
{
	BoundingBox query;
	query.Add( box.GetMin() );
	query.Add( box.GetMax() );
	return QueryNodes( [&]( const BoundingBox& bounds ) { return BoundsOverlap( bounds, query ) ? Overlap::Some : Overlap::None; }, outStats );
}

std::vector<u32> Bvh::Query( const Sphere& sphere, BvhStats* outStats ) const
{
	return QueryNodes( [&]( const BoundingBox& bounds ) { return Intersects( sphere, AxisAlignedBox( bounds ) ) ? Overlap::Some : Overlap::None; }, outStats );
}

std::vector<u32> Bvh::Query( const Frustum& frustum, BvhStats* outStats ) const
{
	auto testNodeFn = [&]( const BoundingBox& bounds ) {
		switch( GetFrustumSide( frustum, AxisAlignedBox( bounds ) ) )
		{
		case FrustumSide::Outside:
			return Overlap::None;
		case FrustumSide::Inside:
			return Overlap::Whole;
		case FrustumSide::Crossing:
			break;
		}
		return Overlap::Some;
	};
	return QueryNodes( testNodeFn, outStats );
}

std::vector<std::pair<u32, u32>> Bvh::GetPairs() const
{
	std::vector<std::pair<u32, u32>> pairs;
	if( m_Root == kNoNode )
		return pairs;

	// Note: The pairs of a node are those inside each child and those between both children
	std::vector<u32> stack = { m_Root };
	while( !stack.empty() )
	{
		const u32 node = stack.back();
		stack.pop_back();
		if( IsLeaf( node ) )
			continue;

		AddPairsBetween( *this, GetChild( node, 0 ), *this, GetChild( node, 1 ), pairs );
		stack.push_back( GetChild( node, 0 ) );
		stack.push_back( GetChild( node, 1 ) );
	}
	return pairs;
}

std::vector<std::pair<u32, u32>> Bvh::GetPairs( const Bvh& other ) const
{
	std::vector<std::pair<u32, u32>> pairs;
	if( m_Root != kNoNode && other.m_Root != kNoNode )
	{
		AddPairsBetween( *this, m_Root, other, other.m_Root, pairs );
	}
	return pairs;
}

void Bvh::AddPairsBetween( const Bvh& first, u32 firstNode, const Bvh& second, u32 secondNode, std::vector<std::pair<u32, u32>>& outPairs )
{
	std::vector<std::pair<u32, u32>> stack = { { firstNode, secondNode } };
	while( !stack.empty() )
	{
		const auto [a, b] = stack.back();
		stack.pop_back();
		if( !BoundsOverlap( first.GetNodeBounds( a ), second.GetNodeBounds( b ) ) )
			continue;

		const bool bLeafA = first.IsLeaf( a );
		const bool bLeafB = second.IsLeaf( b );
		if( bLeafA && bLeafB )
		{
			outPairs.push_back( { first.GetHandle( a ), second.GetHandle( b ) } );
		}
		else if( bLeafB || ( !bLeafA && GetSurfaceArea( first.GetNodeBounds( a ) ) >= GetSurfaceArea( second.GetNodeBounds( b ) ) ) )
		{
			stack.push_back( { first.GetChild( a, 0 ), b } );
			stack.push_back( { first.GetChild( a, 1 ), b } );
		}
		else
		{
			stack.push_back( { a, second.GetChild( b, 0 ) } );
			stack.push_back( { a, second.GetChild( b, 1 ) } );
		}
	}
}
