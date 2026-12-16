#pragma once

#include <math/shapes/sphere.h>
#include <physics/collider/collider.h>

class SphereCollider : public Collider
{
public:
	explicit SphereCollider( float radius = 0.5f )
	    : m_Radius( radius )
	{
	}

	ColliderType GetType() const override { return ColliderType::Sphere; }
	Vec3         GetSupportPoint( const Vec3& direction ) const override { return GetPose().position; }
	float        GetRadius() const override { return m_Radius; }
	Vec3         GetInertia( float mass ) const override;
	bool         Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	void SetRadius( float radius ) { m_Radius = radius; }

	// Note: With its center at the pose
	Sphere GetSphere( const RigidTransform& pose ) const { return Sphere( pose.position, m_Radius ); }

private:
	float m_Radius = 0.5f;
};
