#pragma once

#include <core/math/shapes/orientedBox.h>
#include <core/physics/collider/collider.h>

class BoxCollider : public Collider
{
public:
	explicit BoxCollider( const Vec3& halfSize = Vec3( 0.5f, 0.5f, 0.5f ) )
	    : m_HalfSize( halfSize )
	{
	}

	ColliderType GetType() const override { return ColliderType::Box; }
	void         SetShapeSize( const ShapeSize& size, const Vec3& scale ) override;

	// Note: The feature is the corner's number in BoxTopology
	void        GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;
	BoundingBox GetBounds() const override;
	bool        Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	const Vec3& GetHalfSize() const { return m_HalfSize; }

	OrientedBox GetBox() const;

	MassProperties GetMassProperties() const override;

	void Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid = false ) const override;

private:
	Vec3 m_HalfSize;
};
