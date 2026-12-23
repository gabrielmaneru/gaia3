#include "labScene.h"

#include <core/math/conversions.h>

u32 LabScene::AddHandle( const std::string& name, const Vec3& position )
{
	LabHandle handle;
	handle.name               = name;
	handle.transform.position = position;
	m_Handles.push_back( handle );
	return static_cast<u32>( m_Handles.size() - 1 );
}

bool LabScene::RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const
{
	LabShape shape;
	return GetHandleShape( handle, shape ) && RaycastLabShape( shape, GetHandleMatrix( handle ), ray, outHit );
}

Matrix44 LabScene::GetHandleMatrix( u32 handle ) const
{
	return GetMatrix44FromScaledTransform( m_Handles[handle].transform );
}
