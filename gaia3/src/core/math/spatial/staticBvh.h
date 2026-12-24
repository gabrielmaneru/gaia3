#pragma once

#include <core/math/spatial/bvh.h>

// A tree that is built once, for items that don't move, like the triangles of a mesh. The handle of an item is the index of its box
class StaticBvh : public Bvh
{
public:
	// Note: Replaces the tree. It goes from the root down, and splits the items of each node with the surface area heuristic
	void Build( const std::vector<BoundingBox>& bounds );

	void Clear();

	bool IsEmpty() const { return m_Nodes.empty(); }
	u32  GetNodeCount() const { return static_cast<u32>( m_Nodes.size() ); }

private:
	// Note: Puts the items into bins along each axis, by their center, and chooses the split between two bins where the surface area of each side
	// multiplied by its items is the lowest. The items of the first side go to the front. Returns how many they are, and no side is empty
	static u32 SplitBySurfaceArea( const std::vector<BoundingBox>& bounds, const std::vector<Vec3>& centers, const BoundingBox& centerBounds, std::vector<u32>& order, u32 first, u32 count );
};
