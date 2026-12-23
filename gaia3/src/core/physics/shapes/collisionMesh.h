#pragma once

#include <core/math/boundingBox.h>
#include <core/math/shapes/triangle.h>
#include <core/math/spatial/triangleBvh.h>
#include <core/math/vector.h>
#include <core/physics/shapes/surfaceTriangle.h>
#include <core/system/types.h>

#include <vector>

// A mesh's triangles to collide with, solid only from the side they face
class CollisionMesh
{
public:
	// Note: The scale is for good, as a pose only moves and turns it. Triangles without area are left out
	explicit CollisionMesh( const std::vector<Vec3>& positions, const std::vector<u32>& indices, const Vec3& scale = Vec3::V_One );

	const BoundingBox& GetBounds() const { return m_Bounds; }
	u32                GetTriangleCount() const { return m_Triangles.GetTriangleCount(); }
	Triangle           GetTriangle( u32 triangle ) const { return m_Triangles.GetTriangle( triangle ); }

	// Note: With how it meets the ones around it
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

	// Note: Three for each triangle, from a corner to the next one
	std::vector<SurfaceEdge> m_Edges;
};
