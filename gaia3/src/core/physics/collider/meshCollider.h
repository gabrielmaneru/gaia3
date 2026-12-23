#pragma once

#include <core/physics/collider/collider.h>

#include <utility>
#include <vector>

class CollisionMesh;

// A surface of triangles for what never moves, solid only from the side they face
class MeshCollider : public Collider
{
public:
	// Note: Touches nothing without one
	explicit MeshCollider( shared<const CollisionMesh> mesh = nullptr );

	ColliderType GetType() const override { return ColliderType::Mesh; }

	// Note: The hull's around it, as it isn't convex. What it touches is found triangle by triangle, and its features say which one
	void GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;

	bool IsSurface() const override { return true; }
	void AddTriangles( const BoundingBox& bounds, std::vector<SurfaceTriangle>& outTriangles ) const override;
	bool IsEmpty() const override { return m_Mesh == nullptr; }

	// Note: Around its own box once turned, as looking at every triangle would be slow
	BoundingBox GetBounds() const override;
	bool        Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	const CollisionMesh* GetMesh() const { return m_Mesh.get(); }
	void                 SetMesh( shared<const CollisionMesh> mesh ) { m_Mesh = std::move( mesh ); }

	// Note: Its box's
	MassProperties GetMassProperties() const override;

	// Note: One with too many triangles to draw every frame is only its box
	void Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest ) const override;

private:
	shared<const CollisionMesh> m_Mesh;
};
