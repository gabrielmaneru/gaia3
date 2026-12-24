#include "staticBvh.h"

#include <core/math/mathHelpers.h>

#include <cfloat>

namespace
{
constexpr u32 kBinCount = 12;

u32 GetBin( float center, float lowest, float scale )
{
	return Min<u32>( static_cast<u32>( ( center - lowest ) * scale ), kBinCount - 1 );
}

} // namespace

u32 StaticBvh::SplitBySurfaceArea( const std::vector<BoundingBox>& bounds, const std::vector<Vec3>& centers, const BoundingBox& centerBounds, std::vector<u32>& order, u32 first, u32 count )
{
	struct Bin
	{
		BoundingBox bounds;
		u32         count = 0;
	};

	const Vec3 extent    = centerBounds.GetSize();
	float      bestCost  = FLT_MAX;
	int        bestAxis  = -1;
	u32        bestSplit = 0;
	for( int axis = 0; axis < 3; ++axis )
	{
		// Note: All the centers are at the same place on this axis, so it can't split them
		if( extent[axis] <= 0.0f )
			continue;

		Bin         bins[kBinCount];
		const float scale = static_cast<float>( kBinCount ) / extent[axis];
		for( u32 i = first; i < first + count; ++i )
		{
			Bin& bin = bins[GetBin( centers[order[i]][axis], centerBounds.min[axis], scale )];
			bin.bounds.Add( bounds[order[i]] );
			++bin.count;
		}

		// Note: First the cost of each bin and all the ones after it. Then each split adds the bins before it
		float       afterCost[kBinCount] = {};
		BoundingBox after;
		u32         afterCount = 0;
		for( u32 bin = kBinCount - 1; bin > 0; --bin )
		{
			after.Add( bins[bin].bounds );
			afterCount += bins[bin].count;
			afterCost[bin] = GetSurfaceArea( after ) * static_cast<float>( afterCount );
		}

		BoundingBox before;
		u32         beforeCount = 0;
		for( u32 split = 1; split < kBinCount; ++split )
		{
			before.Add( bins[split - 1].bounds );
			beforeCount += bins[split - 1].count;
			if( beforeCount == 0 || beforeCount == count )
				continue;

			const float cost = GetSurfaceArea( before ) * static_cast<float>( beforeCount ) + afterCost[split];
			if( cost < bestCost )
			{
				bestCost  = cost;
				bestAxis  = axis;
				bestSplit = split;
			}
		}
	}

	// Note: All the centers are at the same point, so any split works
	if( bestAxis < 0 )
		return count / 2;

	const float scale         = static_cast<float>( kBinCount ) / extent[bestAxis];
	auto        isBeforeSplit = [&]( u32 item ) { return GetBin( centers[item][bestAxis], centerBounds.min[bestAxis], scale ) < bestSplit; };

	// Note: Goes from both ends to the middle, swapping the items that are on the wrong side
	u32 left  = first;
	u32 right = first + count;
	while( true )
	{
		while( left < right && isBeforeSplit( order[left] ) )
		{
			++left;
		}
		while( left < right && !isBeforeSplit( order[right - 1] ) )
		{
			--right;
		}
		if( left == right )
			return left - first;

		std::swap( order[left], order[right - 1] );
	}
}

void StaticBvh::Build( const std::vector<BoundingBox>& bounds )
{
	Clear();
	if( bounds.empty() )
		return;

	const u32         count = static_cast<u32>( bounds.size() );
	std::vector<u32>  order;
	std::vector<Vec3> centers;
	order.reserve( count );
	centers.reserve( count );
	for( u32 i = 0; i < count; ++i )
	{
		order.push_back( i );
		centers.push_back( bounds[i].GetCenter() );
	}

	// Note: A node to fill with count items of order, from first. Each leaf has one item, so there are 2 * count - 1 nodes
	struct Range
	{
		u32 node;
		u32 first;
		u32 count;
	};

	m_Nodes.reserve( 2 * count - 1 );
	m_Nodes.emplace_back();
	m_Root                    = 0;
	std::vector<Range> ranges = { { 0, 0, count } };
	while( !ranges.empty() )
	{
		const Range range = ranges.back();
		ranges.pop_back();

		BoundingBox nodeBounds;
		BoundingBox centerBounds;
		for( u32 i = range.first; i < range.first + range.count; ++i )
		{
			nodeBounds.Add( bounds[order[i]] );
			centerBounds.Add( centers[order[i]] );
		}
		m_Nodes[range.node].bounds = nodeBounds;
		if( range.count == 1 )
		{
			m_Nodes[range.node].handle = order[range.first];
			continue;
		}

		const u32 split = SplitBySurfaceArea( bounds, centers, centerBounds, order, range.first, range.count );
		const u32 first = static_cast<u32>( m_Nodes.size() );
		m_Nodes.emplace_back();
		m_Nodes.emplace_back();
		m_Nodes[range.node].children[0] = first;
		m_Nodes[range.node].children[1] = first + 1;
		m_Nodes[first].parent           = range.node;
		m_Nodes[first + 1].parent       = range.node;
		ranges.push_back( { first, range.first, split } );
		ranges.push_back( { first + 1, range.first + split, range.count - split } );
	}

	// Note: Children come after their parent, so going backwards their height is always ready
	for( u32 node = static_cast<u32>( m_Nodes.size() ); node-- > 0; )
	{
		if( !IsLeaf( node ) )
		{
			m_Nodes[node].height = 1 + Max( m_Nodes[GetChild( node, 0 )].height, m_Nodes[GetChild( node, 1 )].height );
		}
	}
}

void StaticBvh::Clear()
{
	m_Nodes.clear();
	m_Root = kNoNode;
}
