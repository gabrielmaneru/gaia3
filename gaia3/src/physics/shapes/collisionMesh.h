#pragma once

#include <core/types.h>
#include <math/boundingBox.h>
#include <math/shapes/triangle.h>
#include <math/spatial/triangleBvh.h>
#include <math/vector.h>

#include <vector>

// How a triangle meets the one across its edge, seen from outside
enum class MeshEdge : u8
{
	Convex, // Sticks out, or has nothing across
	Flat,
	Concave
};

// A mesh's triangles to collide with, solid only from the side they face
class CollisionMesh
{
public:
	// Note: The scale is for good, as a pose only moves and turns it. Triangles without area are left out
	explicit CollisionMesh( const std::vector<Vec3>& positions, const std::vector<u32>& indices, const Vec3& scale = Vec3::V_One );

	const BoundingBox& GetBounds() const { return m_Bounds; }
	u32                GetTriangleCount() const { return m_Triangles.GetTriangleCount(); }
	Triangle           GetTriangle( u32 triangle ) const { return m_Triangles.GetTriangle( triangle ); }

	// Note: From the triangle's corner to its next one
	MeshEdge GetEdge( u32 triangle, u32 corner ) const { return m_Edges[triangle * 3 + corner]; }

	// Note: Of the triangle's edge or corner that reaches the farthest along direction. A corner is convex when either
	// edge there is
	MeshEdge GetFarthestEdge( u32 triangle, const Vec3& direction ) const;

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

	TriangleBvh           m_Triangles;
	BoundingBox           m_Bounds;
	std::vector<MeshEdge> m_Edges;
};
