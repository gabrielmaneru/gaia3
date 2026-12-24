#include "boxCollider.h"

#include <core/editor/debugDraw.h>
#include <core/math/mathHelpers.h>

void BoxCollider::SetShapeSize( const ShapeSize& size, const Vec3& scale )
{
	m_HalfSize = Max( size.size * scale * Scalar( 0.5f ), Vec3( kMinSize, kMinSize, kMinSize ) );
}

void BoxCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	// Note: BoxTopology's numbers, around the min z face and then the max z one
	constexpr u32 kCorners[2][2][2] = { { { 0, 1 }, { 3, 2 } }, { { 4, 5 }, { 7, 6 } } };

	const bool bRight = direction.x >= 0.0f;
	const bool bUp    = direction.y >= 0.0f;
	const bool bBack  = direction.z >= 0.0f;
	const Vec3 corner( bRight ? m_HalfSize.x : -m_HalfSize.x, bUp ? m_HalfSize.y : -m_HalfSize.y, bBack ? m_HalfSize.z : -m_HalfSize.z );
	outSupport = { corner, kCorners[bBack][bUp][bRight] };
}

BoundingBox BoxCollider::GetBounds() const
{
	return BoundingBox{ -m_HalfSize, m_HalfSize };
}

MassProperties BoxCollider::GetMassProperties() const
{
	return GetBoxMassProperties( m_HalfSize );
}

bool BoxCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, GetBox(), outHit ) && outHit.distance <= maxDistance;
}

OrientedBox BoxCollider::GetBox() const
{
	return OrientedBox( Vec3::V_Zero, Matrix33::V_Identity, m_HalfSize );
}

void BoxCollider::Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid ) const
{
	debugDraw::DrawOrientedBox( GetBox().Transformed( pose ), color, bDepthTest, bSolid );
}
