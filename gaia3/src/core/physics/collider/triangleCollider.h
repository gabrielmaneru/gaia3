#pragma once

#include <core/math/shapes/triangle.h>
#include <core/physics/collider/collider.h>

// One triangle of a surface, only used to find contacts. It has no thickness, and only its front is a face
class TriangleCollider : public Collider
{
public:
	explicit TriangleCollider( const Triangle& triangle );

	// Note: Joins the triangle's number in the surface and a feature of the triangle into one number
	static u32 MakeSurfaceFeature( u32 number, u32 feature );
	static u32 GetSurfaceTriangle( u32 surfaceFeature );

	ColliderType    GetType() const override { return ColliderType::Triangle; }
	const Triangle& GetTriangle() const { return m_Triangle; }

	// Note: The feature is the corner, from 0 to 2
	void GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;
	Vec3 GetCentroid() const override;
	bool Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	// Note: Empty, as a triangle never moves
	MassProperties GetMassProperties() const override { return MassProperties(); }

private:
	Triangle m_Triangle;
};
