#include "collider.h"

#include <physics/rigidBody.h>

RigidTransform Collider::GetPose() const
{
	return m_Body != nullptr ? RigidTransform( m_Body->GetCenter(), m_Body->GetOrientation() ) : m_Pose;
}
