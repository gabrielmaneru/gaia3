#pragma once

#include <core/math/spatial/bvh.h>

// A tree built once over items that don't move, like a mesh's triangles. Item i of the boxes it's built from gets
// handle i
class StaticBvh : public Bvh
{
public:
	// Note: Top down, splitting each node's items where the surface area heuristic says a ray tests the fewest, among
	// bins of their centers. Replaces the tree
	void Build( const std::vector<BoundingBox>& bounds );

	void Clear();

	bool IsEmpty() const { return m_Nodes.empty(); }
	u32  GetNodeCount() const { return static_cast<u32>( m_Nodes.size() ); }

private:
	// Note: Sorts the items of order from first, by center, into bins along each axis, and picks the split between two
	// bins where each side's surface area times its count adds up the least. Moves the first side's items to the front
	// and returns how many they are, always some of them but not all
	static u32 SplitBySurfaceArea( const std::vector<BoundingBox>& bounds, const std::vector<Vec3>& centers, const BoundingBox& centerBounds, std::vector<u32>& order, u32 first, u32 count );
};
