#include "capsuleCollider.h"

#include <math/mathDefines.h>
#include <math/mathHelpers.h>

void CapsuleCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	const Segment middle = GetCapsule( GetPose() ).segment;
	if( direction.Dot( middle.b - middle.a ) < 0.0f )
	{
		outSupport = { middle.a, 0 };
	}
	else
	{
		outSupport = { middle.b, 1 };
	}
}

BoundingBox CapsuleCollider::GetBounds() const
{
	const Segment middle = GetCapsule( GetPose() ).segment;
	const Vec3    reach( m_Radius, m_Radius, m_Radius );
	return BoundingBox{ Min( middle.a, middle.b ) - reach, Max( middle.a, middle.b ) + reach };
}

// Note: A cylinder and the two halves of a sphere, sharing the mass by their volumes. The halves are moved out to the
// cylinder's ends, where they are harder to turn around X and Z
MassProperties CapsuleCollider::GetMassProperties() const
{
	// Note: Both volumes over pi * radius^2
	const float cylinderVolume = 2.0f * m_HalfHeight;
	const float sphereVolume   = 4.0f / 3.0f * m_Radius;

	const float cylinderMass = cylinderVolume / ( cylinderVolume + sphereVolume );
	const float sphereMass   = 1.0f - cylinderMass;
	const float radiusSq     = m_Radius * m_Radius;
	const float halfHeightSq = m_HalfHeight * m_HalfHeight;

	const float along  = cylinderMass * radiusSq * 0.5f + sphereMass * radiusSq * 0.4f;
	const float across = cylinderMass * ( radiusSq * 0.25f + halfHeightSq / 3.0f ) + sphereMass * ( radiusSq * 0.4f + halfHeightSq + m_Radius * m_HalfHeight * 0.75f );

	MassProperties result;
	result.volume  = kPi * radiusSq * ( cylinderVolume + sphereVolume );
	result.inertia = Vec3( across, along, across );
	return result;
}

bool CapsuleCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, GetCapsule( GetPose() ), outHit ) && outHit.distance <= maxDistance;
}

void CapsuleCollider::SetShapeSize( const ShapeSize& size, const Vec3& scale )
{
	m_Radius     = Max( size.radius * Max( scale.x, scale.z ), kMinSize );
	m_HalfHeight = Max( size.height * scale.y * 0.5f - m_Radius, 0.0f );
}

Capsule CapsuleCollider::GetCapsule( const RigidTransform& pose ) const
{
	const Vec3 end = pose.rotation.Rotate( Vec3( 0.0f, m_HalfHeight, 0.0f ) );
	return Capsule( Segment( pose.position - end, pose.position + end ), m_Radius );
}

bool IsRound( const Collider& collider )
{
	return collider.GetType() == ColliderType::Sphere || collider.GetType() == ColliderType::Capsule;
}

Capsule MakeRoundCapsule( const Collider& round )
{
	const RigidTransform pose = round.GetPose();
	if( round.GetType() == ColliderType::Capsule )
		return static_cast<const CapsuleCollider&>( round ).GetCapsule( pose );

	return Capsule( Segment( pose.position, pose.position ), round.GetRadius() );
}
