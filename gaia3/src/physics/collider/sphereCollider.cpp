#include "sphereCollider.h"

#include <numbers>

MassProperties SphereCollider::GetShapeMassProperties() const
{
	MassProperties result;
	result.volume  = 4.0f / 3.0f * std::numbers::pi_v<float> * m_Radius * m_Radius * m_Radius;
	result.inertia = Vec3::V_One * Scalar( 0.4f * m_Radius * m_Radius );
	return result;
}

bool SphereCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, GetSphere( GetPose() ), outHit ) && outHit.distance <= maxDistance;
}
