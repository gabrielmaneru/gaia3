#pragma once

#include <core/math/geometry/raycast.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/triangle.h>
#include <core/math/spatial/staticBvh.h>

#include <vector>

// A mesh's triangles and a StaticBvh over them, three indices each into positions, like ModelDrawData's. The tree is
// built the first time it is queried, so a mesh nothing queries never pays for it
class TriangleBvh
{
public:
	void SetMesh( std::vector<Vec3> positions, std::vector<u32> indices );
	void Clear();

	bool IsEmpty() const { return m_Indices.size() < 3; }
	u32  GetTriangleCount() const { return static_cast<u32>( m_Indices.size() / 3 ); }

	const std::vector<Vec3>& GetPositions() const { return m_Positions; }
	const std::vector<u32>&  GetIndices() const { return m_Indices; }

	// Note: In the mesh's own space
	Triangle GetTriangle( u32 triangle ) const;

	// Note: The triangles whose box overlaps the box, in the mesh's own space and in no particular order
	std::vector<u32> Query( const AxisAlignedBox& box ) const;

	// Note: Bvh::Raycast over the triangles, for tests of the caller's own. testTriangleFn( triangle, distance )
	template <typename TestTriangleFn>
	bool Raycast( const Ray& ray, float maxDistance, TestTriangleFn&& testTriangleFn ) const
	{
		BuildTree();
		return m_Tree.Raycast( ray, maxDistance, testTriangleFn );
	}

	// Note: The nearest triangle within maxDistance, in the mesh's own space. outTriangle is its number, its indices
	// start at 3 times it
	bool RaycastLocal( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle, BvhStats* outStats = nullptr ) const;

	// Note: RaycastLocal with the mesh placed by modelMatrix, the ray, maxDistance and the hit all in world space
	bool RaycastWorld( const Ray& ray, const Matrix44& modelMatrix, float maxDistance, RayHit& outHit, u32& outTriangle ) const;

private:
	// Note: Only the first time
	void BuildTree() const;

	std::vector<Vec3> m_Positions;
	std::vector<u32>  m_Indices;

	// Note: Built by the first query, which is why it can change in a const call
	mutable StaticBvh m_Tree;
	mutable bool      m_bTreeBuilt = false;
};
