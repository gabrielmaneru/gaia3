#pragma once

#include <physics/collider/collider.h>

#include <utility>

class CollisionHull;

// A convex solid. Its pose is its center of mass and the axes of its inertia
class HullCollider : public Collider
{
public:
	// Note: Touches nothing without one
	explicit HullCollider( shared<const CollisionHull> hull = nullptr );

	ColliderType GetType() const override { return ColliderType::Hull; }
	Vec3         GetSupportPoint( const Vec3& direction ) const override;
	bool         GetFaceToward( const Vec3& direction, ShapeFace& outFace ) const override;
	bool         IsEmpty() const override { return m_Hull == nullptr; }

	// Note: Without a hull, a sphere's one unit across
	Vec3 GetInertia( float mass ) const override;
	bool Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	const CollisionHull* GetHull() const { return m_Hull.get(); }
	void                 SetHull( shared<const CollisionHull> hull ) { m_Hull = std::move( hull ); }

private:
	shared<const CollisionHull> m_Hull;
};
