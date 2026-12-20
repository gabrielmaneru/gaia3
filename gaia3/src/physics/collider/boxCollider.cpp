#include "boxCollider.h"

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>

void BoxCollider::SetShapeSize( const ShapeSize& size, const Vec3& scale )
{
	m_HalfSize = Max( size.size * scale * Scalar( 0.5f ), Vec3( kMinSize, kMinSize, kMinSize ) );
}

void BoxCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	// Note: BoxTopology's numbers, around the min z face and then the max z one
	constexpr u32 kCorners[2][2][2] = { { { 0, 1 }, { 3, 2 } }, { { 4, 5 }, { 7, 6 } } };

	const RigidTransform pose   = GetPose();
	const Vec3           local  = pose.rotation.Inverse().Rotate( direction );
	const bool           bRight = local.x >= 0.0f;
	const bool           bUp    = local.y >= 0.0f;
	const bool           bBack  = local.z >= 0.0f;
	const Vec3           corner( bRight ? m_HalfSize.x : -m_HalfSize.x, bUp ? m_HalfSize.y : -m_HalfSize.y, bBack ? m_HalfSize.z : -m_HalfSize.z );
	outSupport = { TransformPoint( pose, corner ), kCorners[bBack][bUp][bRight] };
}

// Note: The same as its support points give, and a lot faster
BoundingBox BoxCollider::GetBounds() const
{
	const OrientedBox box = GetBox( GetPose() );
	const Vec3        reach( box.GetReach( Vec3::V_Right ), box.GetReach( Vec3::V_Up ), box.GetReach( Vec3::V_Back ) );
	return BoundingBox{ box.center - reach, box.center + reach };
}

MassProperties BoxCollider::GetMassProperties() const
{
	return GetBoxMassProperties( m_HalfSize );
}

bool BoxCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, GetBox( GetPose() ), outHit ) && outHit.distance <= maxDistance;
}

OrientedBox BoxCollider::GetBox( const RigidTransform& pose ) const
{
	return OrientedBox( pose.position, GetMatrix33FromQuat( pose.rotation ), m_HalfSize );
}
