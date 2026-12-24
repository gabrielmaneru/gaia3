#pragma once

#include <core/math/shapes/capsule.h>
#include <core/physics/collider/collider.h>

// Stands along Y
class CapsuleCollider : public Collider
{
public:
	// Note: halfHeight goes from the center to the middle of each round end
	explicit CapsuleCollider( float radius = 0.5f, float halfHeight = 0.5f )
	    : m_Radius( radius ), m_HalfHeight( halfHeight )
	{
	}

	ColliderType GetType() const override { return ColliderType::Capsule; }
	void         SetShapeSize( const ShapeSize& size, const Vec3& scale ) override;

	// Note: The feature is 0 for the bottom end and 1 for the top one
	void        GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;
	float       GetRadius() const override { return m_Radius; }
	BoundingBox GetBounds() const override;
	bool        Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	float GetHalfHeight() const { return m_HalfHeight; }

	Capsule GetCapsule() const;

	MassProperties GetMassProperties() const override;

	void Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid = false ) const override;

private:
	float m_Radius     = 0.5f;
	float m_HalfHeight = 0.5f;
};

// Note: A sphere or a capsule
bool IsRound( const Collider& collider );

// Note: In the collider's space. A sphere is a capsule without length
Capsule MakeRoundCapsule( const Collider& round );
