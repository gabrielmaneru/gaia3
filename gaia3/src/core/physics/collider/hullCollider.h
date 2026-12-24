#pragma once

#include <core/physics/collider/collider.h>

#include <utility>

class CollisionHull;

// A convex solid, in the space of its hull
class HullCollider : public Collider
{
public:
	// Note: Touches nothing without a hull
	explicit HullCollider( shared<const CollisionHull> hull = nullptr );

	ColliderType GetType() const override { return ColliderType::Hull; }

	// Note: The feature is the corner's number in the hull
	void GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;
	bool IsEmpty() const override { return m_Hull == nullptr; }
	Vec3 GetCentroid() const override;
	bool Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	const CollisionHull* GetHull() const { return m_Hull.get(); }
	void                 SetHull( shared<const CollisionHull> hull ) { m_Hull = std::move( hull ); }

	// Note: Without a hull, those of a sphere of 1 unit across
	MassProperties GetMassProperties() const override;

	void Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid = false ) const override;

private:
	shared<const CollisionHull> m_Hull;
};
