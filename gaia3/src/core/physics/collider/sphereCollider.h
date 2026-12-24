#pragma once

#include <core/math/shapes/sphere.h>
#include <core/physics/collider/collider.h>

class SphereCollider : public Collider
{
public:
	explicit SphereCollider( float radius = 0.5f )
	    : m_Radius( radius )
	{
	}

	ColliderType GetType() const override { return ColliderType::Sphere; }
	void         SetShapeSize( const ShapeSize& size, const Vec3& scale ) override;

	// Note: The farthest point is always the center, so there is a single feature
	void  GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override { outSupport = SupportPointInfo(); }
	float GetRadius() const override { return m_Radius; }
	bool  Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	Sphere GetSphere() const { return Sphere( Vec3::V_Zero, m_Radius ); }

	MassProperties GetMassProperties() const override;

	void Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid = false ) const override;

private:
	float m_Radius = 0.5f;
};
