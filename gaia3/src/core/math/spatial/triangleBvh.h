#pragma once

#include <core/math/geometry/raycast.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/triangle.h>
#include <core/math/spatial/staticBvh.h>

#include <vector>

// The triangles of a mesh with a StaticBvh. Each one is three indices into positions, like in ModelDrawData. The tree is built by the
// first query, so a mesh without queries never needs one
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

	// Note: The triangles whose box overlaps box, in the mesh's own space and in any order
	std::vector<u32> Query( const AxisAlignedBox& box ) const;

	// Note: Like Bvh::Raycast, with testTriangleFn( triangle, distance )
	template <typename TestTriangleFn>
	bool Raycast( const Ray& ray, float maxDistance, TestTriangleFn&& testTriangleFn ) const
	{
		BuildTree();
		return m_Tree.Raycast( ray, maxDistance, testTriangleFn );
	}

	// Note: The nearest triangle within maxDistance, in the mesh's own space. outTriangle is its index, so its indices start at outTriangle * 3
	bool RaycastLocal( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle, BvhStats* outStats = nullptr ) const;

	// Note: The same for a mesh placed by modelMatrix, with the ray, maxDistance and the hit in the world
	bool RaycastWorld( const Ray& ray, const Matrix44& modelMatrix, float maxDistance, RayHit& outHit, u32& outTriangle ) const;

private:
	// Note: Only does something the first time
	void BuildTree() const;

	std::vector<Vec3> m_Positions;
	std::vector<u32>  m_Indices;

	// Note: The first query builds it, so it has to change in const functions
	mutable StaticBvh m_Tree;
	mutable bool      m_bTreeBuilt = false;
};
