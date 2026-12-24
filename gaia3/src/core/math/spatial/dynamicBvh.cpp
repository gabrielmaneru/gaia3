#include "dynamicBvh.h"

#include <core/math/mathHelpers.h>
#include <core/system/log.h>

namespace
{
BoundingBox Merge( const BoundingBox& first, const BoundingBox& second )
{
	BoundingBox merged = first;
	merged.Add( second );
	return merged;
}

bool Holds( const BoundingBox& outer, const BoundingBox& inner )
{
	return outer.min.x <= inner.min.x && outer.min.y <= inner.min.y && outer.min.z <= inner.min.z && inner.max.x <= outer.max.x
	       && inner.max.y <= outer.max.y && inner.max.z <= outer.max.z;
}

} // namespace

u32 DynamicBvh::Add( const BoundingBox& bounds, u32 handle )
{
	const u32 leaf  = AllocateNode();
	BvhNode&  node  = m_Nodes[leaf];
	node.bounds.min = bounds.min - Vec3( Scalar( m_Margin ) );
	node.bounds.max = bounds.max + Vec3( Scalar( m_Margin ) );
	node.handle     = handle;
	node.height     = 0;
	InsertLeaf( leaf );
	++m_LeafCount;
	return leaf;
}

void DynamicBvh::Remove( u32 leaf )
{
	GAIA_ASSERT( leaf < m_Nodes.size() && IsLeaf( leaf ) && m_Nodes[leaf].height == 0 );
	RemoveLeaf( leaf );
	FreeNode( leaf );
	--m_LeafCount;
}

bool DynamicBvh::Move( u32 leaf, const BoundingBox& bounds, const Vec3& displacement )
{
	GAIA_ASSERT( leaf < m_Nodes.size() && IsLeaf( leaf ) && m_Nodes[leaf].height == 0 );
	if( Holds( m_Nodes[leaf].bounds, bounds ) )
		return false;

	RemoveLeaf( leaf );

	// Note: Grows by twice the displacement, on the side it moves to
	BoundingBox fat;
	fat.min = bounds.min - Vec3( Scalar( m_Margin ) );
	fat.max = bounds.max + Vec3( Scalar( m_Margin ) );
	for( int axis = 0; axis < 3; ++axis )
	{
		const float ahead = 2.0f * displacement[axis];
		if( ahead < 0.0f )
		{
			fat.min[axis] += ahead;
		}
		else
		{
			fat.max[axis] += ahead;
		}
	}
	m_Nodes[leaf].bounds = fat;
	InsertLeaf( leaf );
	return true;
}

void DynamicBvh::Clear()
{
	m_Nodes.clear();
	m_Root      = kNoNode;
	m_FreeList  = kNoNode;
	m_LeafCount = 0;
}

u32 DynamicBvh::AllocateNode()
{
	if( m_FreeList == kNoNode )
	{
		m_Nodes.emplace_back();
		return static_cast<u32>( m_Nodes.size() - 1 );
	}

	const u32 node = m_FreeList;
	m_FreeList     = m_Nodes[node].parent;
	m_Nodes[node]  = BvhNode();
	return node;
}

void DynamicBvh::FreeNode( u32 node )
{
	m_Nodes[node]        = BvhNode();
	m_Nodes[node].parent = m_FreeList;
	m_Nodes[node].height = -1;
	m_FreeList           = node;
}

void DynamicBvh::InsertLeaf( u32 leaf )
{
	if( m_Root == kNoNode )
	{
		m_Root               = leaf;
		m_Nodes[leaf].parent = kNoNode;
		return;
	}

	// Note: Going down costs the area that the nodes above grow by. Stopping costs a new parent over this node
	const BoundingBox leafBounds = m_Nodes[leaf].bounds;
	u32               sibling    = m_Root;
	while( !IsLeaf( sibling ) )
	{
		const BvhNode& node        = m_Nodes[sibling];
		const float    area        = GetSurfaceArea( node.bounds );
		const float    mergedArea  = GetSurfaceArea( Merge( node.bounds, leafBounds ) );
		const float    stopCost    = 2.0f * mergedArea;
		const float    inheritCost = 2.0f * ( mergedArea - area );

		float childCost[2];
		for( u32 side = 0; side < 2; ++side )
		{
			const BvhNode& child = m_Nodes[node.children[side]];
			const float    grown = GetSurfaceArea( Merge( child.bounds, leafBounds ) );
			childCost[side]      = ( IsLeaf( node.children[side] ) ? grown : grown - GetSurfaceArea( child.bounds ) ) + inheritCost;
		}

		if( stopCost < childCost[0] && stopCost < childCost[1] )
			break;

		sibling = node.children[childCost[0] < childCost[1] ? 0 : 1];
	}

	const u32 oldParent = m_Nodes[sibling].parent;
	const u32 newParent = AllocateNode();
	BvhNode&  parent    = m_Nodes[newParent];
	parent.parent       = oldParent;
	parent.bounds       = Merge( leafBounds, m_Nodes[sibling].bounds );
	parent.height       = m_Nodes[sibling].height + 1;
	parent.children[0]  = sibling;
	parent.children[1]  = leaf;
	if( oldParent == kNoNode )
	{
		m_Root = newParent;
	}
	else
	{
		BvhNode& above                                       = m_Nodes[oldParent];
		above.children[above.children[0] == sibling ? 0 : 1] = newParent;
	}
	m_Nodes[sibling].parent = newParent;
	m_Nodes[leaf].parent    = newParent;
	Refit( oldParent );
}

void DynamicBvh::RemoveLeaf( u32 leaf )
{
	if( leaf == m_Root )
	{
		m_Root = kNoNode;
		return;
	}

	const u32 parent      = m_Nodes[leaf].parent;
	const u32 grandparent = m_Nodes[parent].parent;
	const u32 sibling     = m_Nodes[parent].children[m_Nodes[parent].children[0] == leaf ? 1 : 0];
	FreeNode( parent );
	m_Nodes[sibling].parent = grandparent;
	if( grandparent == kNoNode )
	{
		m_Root = sibling;
		return;
	}

	BvhNode& above                                      = m_Nodes[grandparent];
	above.children[above.children[0] == parent ? 0 : 1] = sibling;
	Refit( grandparent );
}

void DynamicBvh::Refit( u32 node )
{
	while( node != kNoNode )
	{
		node = Balance( node );

		BvhNode&       refit  = m_Nodes[node];
		const BvhNode& first  = m_Nodes[refit.children[0]];
		const BvhNode& second = m_Nodes[refit.children[1]];
		refit.height          = 1 + Max( first.height, second.height );
		refit.bounds          = Merge( first.bounds, second.bounds );
		node                  = refit.parent;
	}
}

u32 DynamicBvh::Balance( u32 node )
{
	if( IsLeaf( node ) || m_Nodes[node].height < 2 )
		return node;

	// Note: The taller child, called up, takes the place of node. Then node takes the shorter child of up and keeps its other one, and up has node
	// and its own taller child
	const u32 children[2] = { m_Nodes[node].children[0], m_Nodes[node].children[1] };
	const int difference  = m_Nodes[children[1]].height - m_Nodes[children[0]].height;
	if( difference >= -1 && difference <= 1 )
		return node;

	const u32 upSide  = difference > 1 ? 1 : 0;
	const u32 up      = children[upSide];
	const u32 kept    = children[1 - upSide];
	const u32 taller  = m_Nodes[m_Nodes[up].children[0]].height > m_Nodes[m_Nodes[up].children[1]].height ? m_Nodes[up].children[0] : m_Nodes[up].children[1];
	const u32 shorter = m_Nodes[up].children[0] == taller ? m_Nodes[up].children[1] : m_Nodes[up].children[0];

	// Note: Up takes node's place under node's parent
	const u32 parent     = m_Nodes[node].parent;
	m_Nodes[up].parent   = parent;
	m_Nodes[node].parent = up;
	if( parent == kNoNode )
	{
		m_Root = up;
	}
	else
	{
		BvhNode& above                                    = m_Nodes[parent];
		above.children[above.children[0] == node ? 0 : 1] = up;
	}

	m_Nodes[node].children[0] = kept;
	m_Nodes[node].children[1] = shorter;
	m_Nodes[shorter].parent   = node;
	m_Nodes[up].children[0]   = node;
	m_Nodes[up].children[1]   = taller;

	m_Nodes[node].bounds = Merge( m_Nodes[kept].bounds, m_Nodes[shorter].bounds );
	m_Nodes[node].height = 1 + Max( m_Nodes[kept].height, m_Nodes[shorter].height );
	m_Nodes[up].bounds   = Merge( m_Nodes[node].bounds, m_Nodes[taller].bounds );
	m_Nodes[up].height   = 1 + Max( m_Nodes[node].height, m_Nodes[taller].height );
	return up;
}
