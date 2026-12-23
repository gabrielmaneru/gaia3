#pragma once

#include <core/math/spatial/bvh.h>

// A tree of items that move, appear and disappear, like a physics broad phase's bodies. Each item's box in the tree
// is fattened by a margin, so a small move changes nothing, and queries test the fat boxes
class DynamicBvh : public Bvh
{
public:
	// Note: margin is how far each item's box is fattened on every side, in the items' units
	explicit DynamicBvh( float margin = 0.1f )
	    : m_Margin( margin )
	{
	}

	// Note: Returns the item's leaf, which Move and Remove take. handle is the caller's, which the queries give
	u32  Add( const BoundingBox& bounds, u32 handle );
	void Remove( u32 leaf );

	// Note: Reinserts the leaf only when bounds leave its fat box, then fattened further along displacement, the
	// item's move since the last one, so a steady move stays inside longer. True when it was reinserted
	bool Move( u32 leaf, const BoundingBox& bounds, const Vec3& displacement = Vec3::V_Zero );

	void Clear();

	u32 GetLeafCount() const { return m_LeafCount; }

private:
	u32  AllocateNode();
	void FreeNode( u32 node );

	// Note: Next to the sibling that grows the tree's surface area the least, found going down the cheaper child
	void InsertLeaf( u32 leaf );
	void RemoveLeaf( u32 leaf );

	// Note: Up from node to the root, balancing each node and refitting its box and height
	void Refit( u32 node );

	// Note: Turns the taller child up into node's place when its children's heights differ by more than one, returning
	// the node now in that place
	u32 Balance( u32 node );

	// Note: A free node has height -1, and its parent is the next free node
	u32   m_FreeList  = kNoNode;
	u32   m_LeafCount = 0;
	float m_Margin    = 0.1f;
};
