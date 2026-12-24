#pragma once

#include <core/math/shapes/cylinder.h>
#include <core/physics/collider/collider.h>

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

	// Note: Looking at the side, the feature is 0 for the bottom end and 1 for the top one. Looking at a cap, it is a part of the rim,
	// from 2 on
	void        GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;
	bool        IsCurved() const override { return true; }
	BoundingBox GetBounds() const override;
	bool        Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	float GetHalfHeight() const { return m_HalfHeight; }

	Cylinder GetCylinder() const;

	MassProperties GetMassProperties() const override;

	void Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid = false ) const override;

private:
	float m_Radius     = 0.5f;
	float m_HalfHeight = 0.5f;
};
