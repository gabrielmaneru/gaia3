#pragma once

#include <core/math/spatial/bvh.h>

// A tree for items that move, appear and disappear, like the bodies of a broad phase. Each item's box has a margin, so small moves don't
// change the tree. The queries use the boxes with the margin
class DynamicBvh : public Bvh
{
public:
	// Note: margin is how much each box grows on every side
	explicit DynamicBvh( float margin = 0.1f )
	    : m_Margin( margin )
	{
	}

	// Note: Returns the item's leaf, for Move and Remove. The queries give back handle
	u32  Add( const BoundingBox& bounds, u32 handle );
	void Remove( u32 leaf );

	// Note: The leaf only moves in the tree when bounds leaves its box, and then returns true. The new box also grows along displacement, the last
	// move of the item, so a steady move leaves it less often
	bool Move( u32 leaf, const BoundingBox& bounds, const Vec3& displacement = Vec3::V_Zero );

	void Clear();

	u32 GetLeafCount() const { return m_LeafCount; }

private:
	u32  AllocateNode();
	void FreeNode( u32 node );

	// Note: Goes down by the cheaper child to find the place where the tree's surface area grows the least
	void InsertLeaf( u32 leaf );
	void RemoveLeaf( u32 leaf );

	// Note: Goes up from node to the root, balancing each node and updating its box and height
	void Refit( u32 node );

	// Note: When the heights of its children differ by more than one, the taller child takes node's place. Returns the node that is there now
	u32 Balance( u32 node );

	// Note: The first free node. A free node has a height of -1, and its parent is the next free one
	u32   m_FreeList  = kNoNode;
	u32   m_LeafCount = 0;
	float m_Margin    = 0.1f;
};
