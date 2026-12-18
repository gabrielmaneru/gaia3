#pragma once

#include <math/shapes/triangle.h>
#include <physics/collider/collider.h>

// One triangle of a surface, made only to find its contacts. It has no thickness, and only its front is a face
class TriangleCollider : public Collider
{
public:
	// Note: Its corners are in the world, and its pose only says where its center is
	explicit TriangleCollider( const Triangle& triangle );

	// Note: A feature of the whole surface, from the triangle's number in it and one of the triangle's own features
	static u32 MakeSurfaceFeature( u32 number, u32 feature );
	static u32 GetSurfaceTriangle( u32 surfaceFeature );

	ColliderType    GetType() const override { return ColliderType::Triangle; }
	const Triangle& GetTriangle() const { return m_Triangle; }

	// Note: The feature is which corner, from 0 to 2
	void GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;
	bool Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

protected:
	// Note: None, as it never moves
	MassProperties GetShapeMassProperties() const override { return MassProperties(); }

private:
	Triangle m_Triangle;
};
