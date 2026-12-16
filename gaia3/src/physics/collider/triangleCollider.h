#pragma once

#include <math/shapes/triangle.h>
#include <physics/collider/collider.h>

// One triangle of a surface, made only to find its contacts. It has no thickness, and only its front is a face
class TriangleCollider : public Collider
{
public:
	// Note: Its corners are in the world, and its pose only says where its center is
	explicit TriangleCollider( const Triangle& triangle );

	ColliderType GetType() const override { return ColliderType::Triangle; }
	Vec3         GetSupportPoint( const Vec3& direction ) const override;
	bool         GetFaceToward( const Vec3& direction, ShapeFace& outFace ) const override;

	// Note: None, as it never moves
	Vec3 GetInertia( float mass ) const override { return Vec3::V_Zero; }
	bool Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

private:
	Triangle m_Triangle;
};
