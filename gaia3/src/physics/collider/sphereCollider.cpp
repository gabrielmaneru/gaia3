#include "sphereCollider.h"

Vec3 SphereCollider::GetInertia( float mass ) const
{
	return Vec3::V_One * Scalar( 0.4f * mass * m_Radius * m_Radius );
}

bool SphereCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, GetSphere( GetPose() ), outHit ) && outHit.distance <= maxDistance;
}
