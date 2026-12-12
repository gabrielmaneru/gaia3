#include "collider.h"

#include <physics/rigidBody.h>

RigidTransform Collider::GetPose() const
{
	return m_Body != nullptr ? RigidTransform( m_Body->GetCenter(), m_Body->GetOrientation() ) : m_Pose;
}

bool Collider::CanTouch( const Collider& other ) const
{
	return ( m_IncludeFlags & other.m_TypeFlags ) != 0 && ( other.m_IncludeFlags & m_TypeFlags ) != 0;
}
