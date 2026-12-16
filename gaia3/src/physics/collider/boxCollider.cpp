#include "boxCollider.h"

#include <math/conversions.h>
#include <math/matrixTransforms.h>
#include <physics/massProperties.h>
#include <physics/shapes/polytope.h>

Vec3 BoxCollider::GetSupportPoint( const Vec3& direction ) const
{
	const RigidTransform pose   = GetPose();
	const Vec3           local  = pose.rotation.Inverse().Rotate( direction );
	Vec3                 corner = m_HalfSize;
	for( int axis = 0; axis < 3; ++axis )
	{
		corner[axis] = local[axis] < 0.0f ? -m_HalfSize[axis] : m_HalfSize[axis];
	}
	return TransformPoint( pose, corner );
}

bool BoxCollider::GetFaceToward( const Vec3& direction, ShapeFace& outFace ) const
{
	const Polytope box( GetBox( GetPose() ) );
	outFace = MakeShapeFace( box, box.GetFaceToward( direction ) );
	return true;
}

// Note: The same as its support points give, and a lot faster
BoundingBox BoxCollider::GetBounds() const
{
	const OrientedBox box = GetBox( GetPose() );
	const Vec3        reach( box.GetReach( Vec3::V_Right ), box.GetReach( Vec3::V_Up ), box.GetReach( Vec3::V_Back ) );
	return BoundingBox{ box.center - reach, box.center + reach };
}

Vec3 BoxCollider::GetInertia( float mass ) const
{
	return GetBoxInertia( m_HalfSize, mass );
}

bool BoxCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, GetBox( GetPose() ), outHit ) && outHit.distance <= maxDistance;
}

OrientedBox BoxCollider::GetBox( const RigidTransform& pose ) const
{
	return OrientedBox( pose.position, GetMatrix33FromQuat( pose.rotation ), m_HalfSize );
}
