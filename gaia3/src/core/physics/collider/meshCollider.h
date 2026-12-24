#pragma once

#include <core/physics/collider/collider.h>

#include <utility>
#include <vector>

class CollisionMesh;

// A surface of triangles for things that never move. Only the front of each triangle is solid
class MeshCollider : public Collider
{
public:
	// Note: Touches nothing without a mesh
	explicit MeshCollider( shared<const CollisionMesh> mesh = nullptr );

	ColliderType GetType() const override { return ColliderType::Mesh; }

	// Note: Of the hull around the mesh, as a mesh isn't convex. The contacts use its triangles instead
	void GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;

	bool IsSurface() const override { return true; }
	void AddTriangles( const BoundingBox& bounds, std::vector<SurfaceTriangle>& outTriangles ) const override;
	bool IsEmpty() const override { return m_Mesh == nullptr; }

	// Note: Of the turned box of the mesh, as checking every triangle would be slow
	BoundingBox GetBounds() const override;
	bool        Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	const CollisionMesh* GetMesh() const { return m_Mesh.get(); }
	void                 SetMesh( shared<const CollisionMesh> mesh ) { m_Mesh = std::move( mesh ); }

	// Note: Those of the mesh's box
	MassProperties GetMassProperties() const override;

	// Note: A mesh with too many triangles is drawn only as its box
	void Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid = false ) const override;

private:
	shared<const CollisionMesh> m_Mesh;
};
