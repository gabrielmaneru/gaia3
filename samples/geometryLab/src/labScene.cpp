#include "labScene.h"

#include <math/matrixTransforms.h>

u32 LabScene::AddHandle( const std::string& name, const Vec3& position )
{
	LabHandle handle;
	handle.name               = name;
	handle.transform.position = position;
	m_Handles.push_back( handle );
	return static_cast<u32>( m_Handles.size() - 1 );
}

Matrix44 LabScene::GetHandleMatrix( u32 handle ) const
{
	return GetMatrix44FromTransform( m_Handles[handle].transform );
}
