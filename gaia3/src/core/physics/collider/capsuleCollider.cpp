#include "capsuleCollider.h"

#include <core/editor/debugDraw.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>

void CapsuleCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	const bool bUp = direction.y >= 0.0f;
	outSupport     = { Vec3( 0.0f, bUp ? m_HalfHeight : -m_HalfHeight, 0.0f ), bUp ? 1u : 0u };
}

BoundingBox CapsuleCollider::GetBounds() const
{
	const Vec3 reach( m_Radius, m_HalfHeight + m_Radius, m_Radius );
	return BoundingBox{ -reach, reach };
}

// Note: A cylinder and two half spheres that share the mass by their volumes. The half spheres are at the cylinder's ends, which
// makes them harder to turn around X and Z
MassProperties CapsuleCollider::GetMassProperties() const
{
	// Note: Both volumes divided by pi * radius^2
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
	return ::Raycast( ray, GetCapsule(), outHit ) && outHit.distance <= maxDistance;
}

void CapsuleCollider::SetShapeSize( const ShapeSize& size, const Vec3& scale )
{
	m_Radius     = Max( size.radius * Max( scale.x, scale.z ), kMinSize );
	m_HalfHeight = Max( size.height * scale.y * 0.5f - m_Radius, 0.0f );
}

Capsule CapsuleCollider::GetCapsule() const
{
	const Vec3 end( 0.0f, m_HalfHeight, 0.0f );
	return Capsule( Segment( -end, end ), m_Radius );
}

void CapsuleCollider::Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid ) const
{
	debugDraw::DrawCapsule( GetCapsule().Transformed( pose ), pose.rotation, color, bDepthTest, bSolid );
}

bool IsRound( const Collider& collider )
{
	return collider.GetType() == ColliderType::Sphere || collider.GetType() == ColliderType::Capsule;
}

Capsule MakeRoundCapsule( const Collider& round )
{
	if( round.GetType() == ColliderType::Capsule )
		return static_cast<const CapsuleCollider&>( round ).GetCapsule();

	return Capsule( Segment(), round.GetRadius() );
}
