#pragma once

#include <math/shapes/cylinder.h>
#include <physics/collider/collider.h>

// Stands along Y
class CylinderCollider : public Collider
{
public:
	explicit CylinderCollider( float radius = 0.5f, float halfHeight = 0.5f )
	    : m_Radius( radius ), m_HalfHeight( halfHeight )
	{
	}

	ColliderType GetType() const override { return ColliderType::Cylinder; }
	void         SetShapeSize( const ShapeSize& size, const Vec3& scale ) override;

	// Note: The feature looking at its side is which end, 0 at the bottom and 1 at the top. Looking at a cap it is also which part of
	// its rim, from 2 on
	void        GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;
	bool        IsCurved() const override { return true; }
	BoundingBox GetBounds() const override;
	bool        Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	float GetHalfHeight() const { return m_HalfHeight; }

	// Note: With its center at the pose
	Cylinder GetCylinder( const RigidTransform& pose ) const;

	MassProperties GetMassProperties() const override;

private:
	float m_Radius     = 0.5f;
	float m_HalfHeight = 0.5f;
};
