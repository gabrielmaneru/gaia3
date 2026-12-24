#include "labScene.h"

#include <core/math/conversions.h>

void LabScene::StartAgain()
{
	SetAnimated( true );
}

void LabScene::SetSetup( u32 setup )
{
	m_Setup      = setup;
	m_bWireframe = m_Setups[setup].bWireframe;
	SetAnimated( !m_bDetails );
}

bool LabScene::HasPaths() const
{
	for( const LabHandle& handle : m_Handles )
	{
		if( handle.pathFn )
			return true;
	}
	return false;
}

void LabScene::SetAnimated( bool bAnimated )
{
	m_bAnimated = bAnimated;
	m_PathTime  = 0.0f;
}

void LabScene::MoveHandles( float deltaTime )
{
	if( !m_bAnimated )
		return;

	for( LabHandle& handle : m_Handles )
	{
		if( handle.pathFn )
		{
			handle.transform = handle.pathFn( m_PathTime );
		}
	}
	m_PathTime += deltaTime;
}

void LabScene::SetShowsDetails( bool bDetails )
{
	m_bDetails = bDetails;
	if( bDetails )
	{
		SetAnimated( false );
	}
	else if( m_Selected != kNoHandle && !IsHandleShown( m_Selected ) )
	{
		m_Selected = kNoHandle;
	}
}

LabSetup& LabScene::AddSetup( const char* name, const char* description )
{
	LabSetup setup;
	setup.name        = name;
	setup.description = description;
	m_Setups.push_back( setup );
	return m_Setups.back();
}

u32 LabScene::AddHandle( const std::string& name, const Vec3& position )
{
	LabHandle handle;
	handle.name               = name;
	handle.transform.position = position;
	m_Handles.push_back( handle );
	return static_cast<u32>( m_Handles.size() - 1 );
}

void LabScene::SetPath( u32 handle, const LabPathFn& pathFn )
{
	m_Handles[handle].pathFn = pathFn;
}

bool LabScene::RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const
{
	LabShape shape;
	return GetHandleShape( handle, shape ) && RaycastLabShape( shape, GetHandleMatrix( handle ), ray, outHit );
}

LabLook LabScene::GetLook() const
{
	if( !m_bWireframe )
		return LabLook::Models;

	return m_Setups[m_Setup].bKeepsModels ? LabLook::WireframeOverModels : LabLook::Wireframe;
}

Matrix44 LabScene::GetHandleMatrix( u32 handle ) const
{
	return GetMatrix44FromScaledTransform( m_Handles[handle].transform );
}
