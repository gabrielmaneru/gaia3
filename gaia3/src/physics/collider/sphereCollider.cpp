#include "sphereCollider.h"

#include <math/mathDefines.h>
#include <math/mathHelpers.h>

void SphereCollider::SetShapeSize( const ShapeSize& size, const Vec3& scale )
{
	m_Radius = Max( size.radius * Max( Max( scale.x, scale.z ), scale.y ), kMinSize );
}

MassProperties SphereCollider::GetMassProperties() const
{
	MassProperties result;
	result.volume  = 4.0f / 3.0f * kPi * m_Radius * m_Radius * m_Radius;
	result.inertia = Vec3::V_One * Scalar( 0.4f * m_Radius * m_Radius );
	return result;
}

bool SphereCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, GetSphere( GetPose() ), outHit ) && outHit.distance <= maxDistance;
}
