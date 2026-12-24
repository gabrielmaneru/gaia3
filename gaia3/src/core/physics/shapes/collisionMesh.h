#pragma once

#include <core/math/boundingBox.h>
#include <core/math/shapes/triangle.h>
#include <core/math/spatial/triangleBvh.h>
#include <core/math/vector.h>
#include <core/physics/shapes/surfaceTriangle.h>
#include <core/system/types.h>

#include <vector>

// The triangles of a mesh to collide with. Only their front is solid
class CollisionMesh
{
public:
	// Note: The scale is applied to the positions, as a pose can only move and turn the mesh. Triangles without area are left out
	explicit CollisionMesh( const std::vector<Vec3>& positions, const std::vector<u32>& indices, const Vec3& scale = Vec3::V_One );

	const BoundingBox& GetBounds() const { return m_Bounds; }
	u32                GetTriangleCount() const { return m_Triangles.GetTriangleCount(); }
	Triangle           GetTriangle( u32 triangle ) const { return m_Triangles.GetTriangle( triangle ); }

	// Note: The triangle, and how each of its edges meets the next triangle
	SurfaceTriangle GetSurfaceTriangle( u32 triangle ) const;

	// Note: The triangles whose box overlaps bounds, in no particular order
	std::vector<u32> Query( const BoundingBox& bounds ) const { return m_Triangles.Query( AxisAlignedBox( bounds ) ); }

	// Note: See TriangleBvh::Raycast
	template <typename TestTriangleFn>
	bool Raycast( const Ray& ray, float maxDistance, TestTriangleFn&& testTriangleFn ) const
	{
		return m_Triangles.Raycast( ray, maxDistance, testTriangleFn );
	}

private:
	void FindEdges( const std::vector<u32>& indices );

	TriangleBvh m_Triangles;
	BoundingBox m_Bounds;

	// Note: Three for each triangle, where each edge goes from a corner to the next one
	std::vector<SurfaceEdge> m_Edges;
};
