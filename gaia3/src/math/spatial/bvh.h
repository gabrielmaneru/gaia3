#pragma once

#include <core/types.h>
#include <math/boundingBox.h>
#include <math/geometry/intersection.h>
#include <math/shapes/axisAlignedBox.h>
#include <math/shapes/frustum.h>
#include <math/shapes/ray.h>
#include <math/shapes/sphere.h>
#include <math/vector.h>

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
// caller tests the items themselves in visitFn or testItemFn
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
		return BoxCast( ray, Vec3::V_Zero, maxDistance, testItemFn, outStats );
	}

	// Note: Raycast for a box around the ray's origin that moves along it, for anything that fits in it
	template <typename TestItemFn>
	bool BoxCast( const Ray& ray, const Vec3& halfSize, float maxDistance, TestItemFn&& testItemFn, BvhStats* outStats = nullptr ) const
	{
		// Note: The same as a ray against boxes that much larger
		auto enterNode = [this, &ray, &halfSize, inverse = GetInverseDirection( ray.direction )]( u32 node, float farthest, float& outEntry ) {
			const BoundingBox& bounds = GetNodeBounds( node );
			return RaycastBounds( ray.origin, inverse, BoundingBox{ bounds.min - halfSize, bounds.max + halfSize }, farthest, outEntry );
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

	// Note: Every item whose box the ray crosses before maxDistance, in no particular order. visitFn( handle )
	template <typename VisitFn>
	void RaycastAll( const Ray& ray, float maxDistance, VisitFn&& visitFn, BvhStats* outStats = nullptr ) const
	{
		const Vec3 inverse = GetInverseDirection( ray.direction );
		QueryNodes(
		    [&]( const BoundingBox& bounds ) {
			    float entry = 0.0f;
			    return RaycastBounds( ray.origin, inverse, bounds, maxDistance, entry ) ? Overlap::Some : Overlap::None;
		    },
		    visitFn,
		    outStats );
	}

	// Note: Every item whose box overlaps the shape. visitFn( handle )
	template <typename VisitFn>
	void Query( const AxisAlignedBox& box, VisitFn&& visitFn, BvhStats* outStats = nullptr ) const
	{
		BoundingBox query;
		query.Add( box.GetMin() );
		query.Add( box.GetMax() );
		QueryNodes( [&]( const BoundingBox& bounds ) { return BoundsOverlap( bounds, query ) ? Overlap::Some : Overlap::None; }, visitFn, outStats );
	}

	template <typename VisitFn>
	void Query( const Sphere& sphere, VisitFn&& visitFn, BvhStats* outStats = nullptr ) const
	{
		QueryNodes( [&]( const BoundingBox& bounds ) { return Intersects( sphere, AxisAlignedBox( bounds ) ) ? Overlap::Some : Overlap::None; }, visitFn, outStats );
	}

	// Note: Every item whose box isn't outside the frustum, by GetFrustumSide. A node wholly inside gives all its items
	// without testing them
	template <typename VisitFn>
	void Query( const Frustum& frustum, VisitFn&& visitFn, BvhStats* outStats = nullptr ) const
	{
		QueryNodes(
		    [&]( const BoundingBox& bounds ) {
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
		    },
		    visitFn,
		    outStats );
	}

	// Note: Every two items whose boxes overlap, each pair once. visitFn( handle, otherHandle )
	template <typename VisitFn>
	void GetPairs( VisitFn&& visitFn ) const
	{
		if( m_Root == kNoNode )
			return;

		// Note: Each node's pairs are those within each child and those between its two children
		std::vector<u32> stack = { m_Root };
		while( !stack.empty() )
		{
			const u32 node = stack.back();
			stack.pop_back();
			if( IsLeaf( node ) )
				continue;

			GetPairsBetween( *this, GetChild( node, 0 ), *this, GetChild( node, 1 ), visitFn );
			stack.push_back( GetChild( node, 0 ) );
			stack.push_back( GetChild( node, 1 ) );
		}
	}

	// Note: Every item here whose box overlaps an item's box in other. visitFn( handle, otherHandle )
	template <typename VisitFn>
	void GetPairs( const Bvh& other, VisitFn&& visitFn ) const
	{
		if( m_Root != kNoNode && other.m_Root != kNoNode )
		{
			GetPairsBetween( *this, m_Root, other, other.m_Root, visitFn );
		}
	}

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

	// Note: Down every node testNodeFn doesn't rule out. testNodeFn( bounds ) gives an Overlap, Whole takes every item
	// below without testing further
	template <typename TestNodeFn, typename VisitFn>
	void QueryNodes( TestNodeFn&& testNodeFn, VisitFn&& visitFn, BvhStats* outStats ) const
	{
		if( m_Root == kNoNode )
			return;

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
				visitFn( GetHandle( node ) );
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

		// Note: The leaves below wholly overlapped nodes, without testing them
		while( !whole.empty() )
		{
			const u32 node = whole.back();
			whole.pop_back();
			if( IsLeaf( node ) )
			{
				visitFn( GetHandle( node ) );
				continue;
			}
			whole.push_back( GetChild( node, 0 ) );
			whole.push_back( GetChild( node, 1 ) );
		}
	}

	// Note: Both trees down together from two nodes, splitting the larger node while the boxes overlap
	template <typename VisitFn>
	static void GetPairsBetween( const Bvh& first, u32 firstNode, const Bvh& second, u32 secondNode, VisitFn&& visitFn )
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
				visitFn( first.GetHandle( a ), second.GetHandle( b ) );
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
};
