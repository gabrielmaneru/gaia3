#pragma once

#include <math/geometry/raycast.h>
#include <math/spatial/staticBvh.h>

#include <vector>

// A mesh's triangles and a StaticBvh over them, three indices each into positions, like ModelData's. The tree is
// built the first time a ray is cast, so a mesh nothing raycasts never pays for it
class TriangleBvh
{
public:
	void SetMesh( std::vector<Vec3> positions, std::vector<u32> indices );
	void Clear();

	bool IsEmpty() const { return m_Indices.size() < 3; }
	u32  GetTriangleCount() const { return static_cast<u32>( m_Indices.size() / 3 ); }

	// Note: The nearest triangle within maxDistance, in the mesh's own space. outTriangle is its number, its indices
	// start at 3 times it
	bool RaycastLocal( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle, BvhStats* outStats = nullptr ) const;

	// Note: RaycastLocal with the mesh placed by modelMatrix, the ray, maxDistance and the hit all in world space
	bool RaycastWorld( const Ray& ray, const Matrix44& modelMatrix, float maxDistance, RayHit& outHit, u32& outTriangle ) const;

private:
	std::vector<Vec3> m_Positions;
	std::vector<u32>  m_Indices;

	// Note: Built by the first raycast, which is why it can change in a const call
	mutable StaticBvh m_Tree;
	mutable bool      m_bTreeBuilt = false;
};
