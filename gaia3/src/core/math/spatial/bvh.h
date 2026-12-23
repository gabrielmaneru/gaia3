#pragma once

#include <core/math/boundingBox.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/frustum.h>
#include <core/math/shapes/ray.h>
#include <core/math/shapes/sphere.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <utility>
#include <vector>

// Note: How much of a tree a query looked at, to compare with testing every item
struct BvhStats
{
	u32 nodesVisited = 0;
	u32 itemsTested  = 0;
};

// Note: One node of a tree, a leaf when it has no children. A leaf holds one item, known by the handle its caller
// gave it. The height is the longest way down to a leaf
struct BvhNode
{
	static constexpr u32 kNoNode = ~0u;

	BoundingBox bounds;
	u32         parent      = kNoNode;
	u32         children[2] = { kNoNode, kNoNode };
	u32         handle      = 0;
	int         height      = 0;
};

// The nodes StaticBvh and DynamicBvh both fill, and the queries on them. The queries test the items' boxes, the
// caller tests the items themselves, in testItemFn for a ray
class Bvh
{
public:
	static constexpr u32 kNoNode = BvhNode::kNoNode;

	u32                GetRoot() const { return m_Root; }
	bool               IsLeaf( u32 node ) const { return m_Nodes[node].children[0] == kNoNode; }
	u32                GetChild( u32 node, u32 side ) const { return m_Nodes[node].children[side]; }
	u32                GetParent( u32 node ) const { return m_Nodes[node].parent; }
	const BoundingBox& GetNodeBounds( u32 node ) const { return m_Nodes[node].bounds; }

	// Note: A leaf's item
	u32 GetHandle( u32 node ) const { return m_Nodes[node].handle; }

	// Note: The longest way down to a leaf, 0 for a leaf
	u32 GetHeight( u32 node ) const { return static_cast<u32>( m_Nodes[node].height ); }

	// Note: The nearest item along the ray. testItemFn( handle, distance ) tests the item, and when it is hit nearer
	// than distance lowers distance to the hit and returns true. Nodes are visited nearest first, and skipped when
	// entered past the nearest hit so far. maxDistance is the farthest hit wanted
	template <typename TestItemFn>
	bool Raycast( const Ray& ray, float maxDistance, TestItemFn&& testItemFn, BvhStats* outStats = nullptr ) const
	{
		auto enterNode = [this, &ray, inverse = GetInverseDirection( ray.direction )]( u32 node, float farthest, float& outEntry ) {
			return RaycastBounds( ray.origin, inverse, GetNodeBounds( node ), farthest, outEntry );
		};

		const u32 root  = m_Root;
		float     entry = 0.0f;
		if( root == kNoNode || !enterNode( root, maxDistance, entry ) )
			return false;

		bool                               bHit    = false;
		float                              nearest = maxDistance;
		std::vector<std::pair<u32, float>> stack   = { { root, entry } };
		while( !stack.empty() )
		{
			const auto [node, nodeEntry] = stack.back();
			stack.pop_back();
			if( nodeEntry > nearest )
				continue;

			Count( outStats, IsLeaf( node ) );
			if( IsLeaf( node ) )
			{
				bHit = testItemFn( GetHandle( node ), nearest ) || bHit;
				continue;
			}

			const u32  first       = GetChild( node, 0 );
			const u32  second      = GetChild( node, 1 );
			float      firstEntry  = 0.0f;
			float      secondEntry = 0.0f;
			const bool bFirst      = enterNode( first, nearest, firstEntry );
			const bool bSecond     = enterNode( second, nearest, secondEntry );

			// Note: The farther one goes on the stack first, so the nearer one is visited first
			if( bFirst && bSecond && firstEntry < secondEntry )
			{
				stack.push_back( { second, secondEntry } );
				stack.push_back( { first, firstEntry } );
			}
			else
			{
				if( bFirst )
					stack.push_back( { first, firstEntry } );
				if( bSecond )
					stack.push_back( { second, secondEntry } );
			}
		}
		return bHit;
	}

	// Note: Every item whose box the ray crosses before maxDistance, in no particular order
	std::vector<u32> RaycastAll( const Ray& ray, float maxDistance, BvhStats* outStats = nullptr ) const;

	// Note: Every item whose box overlaps the shape, in no particular order
	std::vector<u32> Query( const AxisAlignedBox& box, BvhStats* outStats = nullptr ) const;
	std::vector<u32> Query( const Sphere& sphere, BvhStats* outStats = nullptr ) const;

	// Note: Every item whose box isn't outside the frustum, by GetFrustumSide. A node wholly inside gives all its items
	// without testing them
	std::vector<u32> Query( const Frustum& frustum, BvhStats* outStats = nullptr ) const;

	// Note: Every two items whose boxes overlap, each pair once
	std::vector<std::pair<u32, u32>> GetPairs() const;

	// Note: Every item here, first, whose box overlaps an item's box in other
	std::vector<std::pair<u32, u32>> GetPairs( const Bvh& other ) const;

protected:
	// Note: The area of its six faces, zero for an empty box. What a box costs in the surface area heuristic, as the
	// chance a ray hits a box is about proportional to its area
	static float GetSurfaceArea( const BoundingBox& box );

	// Note: 1 over each coordinate, huge instead of infinite for a 0, as infinity times 0 would give NaN
	static Vec3 GetInverseDirection( const Vec3& direction );

	// Note: Where a ray enters the box, 0 when it starts inside, false when it misses it or enters past maxDistance.
	// Slabs, with the inverse of the ray's direction from GetInverseDirection. The faces count as inside
	static bool RaycastBounds( const Vec3& origin, const Vec3& inverseDirection, const BoundingBox& box, float maxDistance, float& outEntry );

	// Note: Touching counts
	static bool BoundsOverlap( const BoundingBox& first, const BoundingBox& second );

	std::vector<BvhNode> m_Nodes;
	u32                  m_Root = kNoNode;

private:
	enum class Overlap : u8
	{
		None,
		Some,
		Whole
	};

	static void Count( BvhStats* outStats, bool bLeaf )
	{
		if( outStats == nullptr )
			return;

		++outStats->nodesVisited;
		if( bLeaf )
		{
			++outStats->itemsTested;
		}
	}

	// Note: The items of every node testNodeFn doesn't rule out. testNodeFn( bounds ) gives an Overlap, Whole takes every
	// item below without testing further
	template <typename TestNodeFn>
	std::vector<u32> QueryNodes( TestNodeFn&& testNodeFn, BvhStats* outStats ) const;

	// Note: Both trees down together from two nodes, splitting the larger node while the boxes overlap
	static void AddPairsBetween( const Bvh& first, u32 firstNode, const Bvh& second, u32 secondNode, std::vector<std::pair<u32, u32>>& outPairs );
};
