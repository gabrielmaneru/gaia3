#pragma once

#include <math/shapes/orientedBox.h>
#include <physics/collider/collider.h>

class BoxCollider : public Collider
{
public:
	explicit BoxCollider( const Vec3& halfSize = Vec3( 0.5f, 0.5f, 0.5f ) )
	    : m_HalfSize( halfSize )
	{
	}

	ColliderType GetType() const override { return ColliderType::Box; }
	Vec3         GetSupportPoint( const Vec3& direction ) const override;
	bool         GetFaceToward( const Vec3& direction, ShapeFace& outFace ) const override;
	BoundingBox  GetBounds() const override;
	Vec3         GetInertia( float mass ) const override;
	bool         Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	const Vec3& GetHalfSize() const { return m_HalfSize; }
	void        SetHalfSize( const Vec3& halfSize ) { m_HalfSize = halfSize; }

	// Note: With its center at the pose
	OrientedBox GetBox( const RigidTransform& pose ) const;

private:
	Vec3 m_HalfSize;
};
