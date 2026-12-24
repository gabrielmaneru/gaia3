#include "collider.h"

#include <core/math/matrixTransforms.h>

BoundingBox Collider::GetBounds() const
{
	return GetTransformedBounds( *this, RigidTransform::V_Identity );
}

RigidTransform Collider::FindShapePose( const RigidTransform& pose, u32 index ) const
{
	// Note: The only shape of a simple collider is itself
	return &GetShape( index ) == this ? pose : pose * GetShapePose( index );
}

void GetTransformedSupportPoint( const Collider& collider, const RigidTransform& pose, const Vec3& direction, SupportPointInfo& outSupport )
{
	collider.GetSupportPoint( pose.rotation.Inverse().Rotate( direction ), outSupport );
	outSupport.point = TransformPoint( pose, outSupport.point );
}

BoundingBox GetTransformedBounds( const Collider& collider, const RigidTransform& pose )
{
	const Vec3  reach( collider.GetRadius(), collider.GetRadius(), collider.GetRadius() );
	BoundingBox bounds;
	for( int axis = 0; axis < 3; ++axis )
	{
		SupportPointInfo farthest;
		SupportPointInfo nearest;
		Vec3             direction = Vec3::V_Zero;
		direction[axis]            = 1.0f;
		GetTransformedSupportPoint( collider, pose, direction, farthest );
		GetTransformedSupportPoint( collider, pose, -direction, nearest );
		bounds.Add( farthest.point + reach );
		bounds.Add( nearest.point - reach );
	}
	return bounds;
}

bool RaycastTransformed( const Collider& collider, const RigidTransform& pose, const Ray& ray, float maxDistance, RayHit& outHit )
{
	if( !collider.Raycast( ray.Transformed( Inverse( pose ) ), maxDistance, outHit ) )
		return false;

	outHit.point  = TransformPoint( pose, outHit.point );
	outHit.normal = TransformDirection( pose, outHit.normal );
	return true;
}
