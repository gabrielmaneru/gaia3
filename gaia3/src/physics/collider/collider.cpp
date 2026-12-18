#include "collider.h"

#include <physics/rigidBody.h>

RigidTransform Collider::GetPose() const
{
	return GetPoseOn( m_Body != nullptr ? m_Body->GetPose() : m_Pose );
}

RigidTransform Collider::GetPoseOn( const RigidTransform& bodyPose ) const
{
	// Note: Most have none, and support points ask for it all the time
	if( m_Offset == Vec3::V_Zero )
		return bodyPose;

	return RigidTransform( bodyPose.position + bodyPose.rotation.Rotate( m_Offset ), bodyPose.rotation );
}

MassProperties Collider::GetMassProperties() const
{
	MassProperties properties = GetShapeMassProperties();
	properties.centroid += m_Offset;
	return properties;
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
