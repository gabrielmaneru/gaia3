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

// How much of a tree a query looked at, to compare it with testing every item
struct BvhStats
{
	u32 nodesVisited = 0;
	u32 itemsTested  = 0;
};

// A node of a tree. A node without children is a leaf, which has one item, known by the handle that its owner gave it. The height is the
// longest way down to a leaf
struct BvhNode
{
	static constexpr u32 kNoNode = ~0u;

	BoundingBox bounds;
	u32         parent      = kNoNode;
	u32         children[2] = { kNoNode, kNoNode };
	u32         handle      = 0;
	int         height      = 0;
};

// The nodes and queries that StaticBvh and DynamicBvh share. The queries only test the boxes of the items, and the caller tests the items
// themselves
class Bvh
{
public:
	static constexpr u32 kNoNode = BvhNode::kNoNode;

	u32                GetRoot() const { return m_Root; }
	bool               IsLeaf( u32 node ) const { return m_Nodes[node].children[0] == kNoNode; }
	u32                GetChild( u32 node, u32 side ) const { return m_Nodes[node].children[side]; }
	u32                GetParent( u32 node ) const { return m_Nodes[node].parent; }
	const BoundingBox& GetNodeBounds( u32 node ) const { return m_Nodes[node].bounds; }

	// Note: The item of a leaf
	u32 GetHandle( u32 node ) const { return m_Nodes[node].handle; }

	// Note: The longest way down to a leaf, so a leaf has 0
	u32 GetHeight( u32 node ) const { return static_cast<u32>( m_Nodes[node].height ); }

	// Note: Finds the nearest item along the ray. testItemFn( handle, distance ) tests an item, and if the hit is nearer than distance, it lowers
	// distance and returns true. Nearer nodes go first, and those beyond the nearest hit are skipped. maxDistance is the farthest hit allowed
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

			// Note: The farther child goes on the stack first, so the nearer one is visited first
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

	// Note: Every item whose box the ray enters before maxDistance, in any order
	std::vector<u32> RaycastAll( const Ray& ray, float maxDistance, BvhStats* outStats = nullptr ) const;

	// Note: Every item whose box overlaps the shape, in any order
	std::vector<u32> Query( const AxisAlignedBox& box, BvhStats* outStats = nullptr ) const;
	std::vector<u32> Query( const Sphere& sphere, BvhStats* outStats = nullptr ) const;

	// Note: Every item whose box isn't outside the frustum. When a node is wholly inside, all its items are added without testing them
	std::vector<u32> Query( const Frustum& frustum, BvhStats* outStats = nullptr ) const;

	// Note: Every two items whose boxes overlap, with each pair once
	std::vector<std::pair<u32, u32>> GetPairs() const;

	// Note: The items of this tree whose box overlaps one of the other tree. This tree's item goes first in each pair
	std::vector<std::pair<u32, u32>> GetPairs( const Bvh& other ) const;

protected:
	// Note: The area of the six faces, or 0 for an empty box. The surface area heuristic uses it as the cost of a box, as the chance that a ray
	// hits a box grows with its area
	static float GetSurfaceArea( const BoundingBox& box );

	// Note: 1 divided by each coordinate. A 0 gives a huge number instead of infinity, as infinity times 0 isn't a number
	static Vec3 GetInverseDirection( const Vec3& direction );

	// Note: Where the ray enters the box, or 0 when it starts inside. Returns false when it misses the box or enters after maxDistance. It uses the
	// slab method, with the direction from GetInverseDirection. The faces count as inside
	static bool RaycastBounds( const Vec3& origin, const Vec3& inverseDirection, const BoundingBox& box, float maxDistance, float& outEntry );

	// Note: Boxes that only touch count too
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

	// Note: Every item of the nodes that testNodeFn( bounds ) accepts. When it gives Whole, everything under the node is added without more tests
	template <typename TestNodeFn>
	std::vector<u32> QueryNodes( TestNodeFn&& testNodeFn, BvhStats* outStats ) const;

	// Note: Goes down both trees at once, always splitting the larger node, while their boxes overlap
	static void AddPairsBetween( const Bvh& first, u32 firstNode, const Bvh& second, u32 secondNode, std::vector<std::pair<u32, u32>>& outPairs );
};
