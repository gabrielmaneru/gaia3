#pragma once

#include <math/shapes/capsule.h>
#include <physics/collider/collider.h>

// Stands along Y
class CapsuleCollider : public Collider
{
public:
	// Note: halfHeight goes from its center to the middle of each round end
	explicit CapsuleCollider( float radius = 0.5f, float halfHeight = 0.5f )
	    : m_Radius( radius ), m_HalfHeight( halfHeight )
	{
	}

	ColliderType GetType() const override { return ColliderType::Capsule; }
	void         SetShapeSize( const ShapeSize& size, const Vec3& scale ) override;

	// Note: The feature is which end, 0 at the bottom and 1 at the top
	void        GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;
	float       GetRadius() const override { return m_Radius; }
	BoundingBox GetBounds() const override;
	bool        Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	float GetHalfHeight() const { return m_HalfHeight; }

	// Note: With its center at the pose
	Capsule GetCapsule( const RigidTransform& pose ) const;

	MassProperties GetMassProperties() const override;

private:
	float m_Radius     = 0.5f;
	float m_HalfHeight = 0.5f;
};

// Note: A sphere or a capsule
bool IsRound( const Collider& collider );

// Note: A round collider where it is. A sphere is a capsule whose ends meet
Capsule MakeRoundCapsule( const Collider& round );
