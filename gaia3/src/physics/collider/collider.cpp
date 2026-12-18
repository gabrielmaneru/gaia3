#include "collider.h"

#include <physics/rigidBody.h>

RigidTransform Collider::GetPose() const
{
	return m_Body != nullptr ? m_Body->GetPose() : m_Pose;
}

BoundingBox Collider::GetBounds() const
{
	const Vec3  reach( GetRadius(), GetRadius(), GetRadius() );
	BoundingBox bounds;
	for( int axis = 0; axis < 3; ++axis )
	{
		SupportPointInfo farthest;
		SupportPointInfo nearest;
		Vec3             direction = Vec3::V_Zero;
		direction[axis]            = 1.0f;
		GetSupportPoint( direction, farthest );
		GetSupportPoint( -direction, nearest );
		bounds.Add( farthest.point + reach );
		bounds.Add( nearest.point - reach );
	}
	return bounds;
}
