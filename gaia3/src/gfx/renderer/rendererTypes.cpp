#include "rendererTypes.h"

#include <core/app.h>
#include <gfx/renderer/renderer.h>

#include <algorithm>

void Renderable::Register()
{
	if( m_RenderHandle != kNoHandle )
		return;

	Renderer& renderer = App::GetRenderer();
	if( renderer.m_FreeHandles.empty() )
	{
		m_RenderHandle = static_cast<u32>( renderer.m_Renderables.size() );
		renderer.m_Renderables.push_back( this );
	}
	else
	{
		m_RenderHandle = renderer.m_FreeHandles.back();
		renderer.m_FreeHandles.pop_back();
		renderer.m_Renderables[m_RenderHandle] = this;
	}
	++renderer.m_RenderableCount;
}

void Renderable::Unregister()
{
	if( m_RenderHandle == kNoHandle )
		return;

	Renderer& renderer = App::GetRenderer();
	if( m_RenderLeaf != kNoHandle )
	{
		renderer.m_RenderableTree.Remove( m_RenderLeaf );
	}
	renderer.m_Renderables[m_RenderHandle] = nullptr;
	renderer.m_FreeHandles.push_back( m_RenderHandle );
	--renderer.m_RenderableCount;

	m_RenderHandle = kNoHandle;
	m_RenderLeaf   = kNoHandle;
}
void RenderCamera::Register()
{
	std::vector<RenderCamera*>& vecCameras = App::GetRenderer().m_Cameras;

	if( std::find( vecCameras.begin(), vecCameras.end(), this ) == vecCameras.end() )
		vecCameras.push_back( this );
}

void RenderCamera::Unregister()
{
	std::vector<RenderCamera*>& vecCameras = App::GetRenderer().m_Cameras;

	auto it = std::find( vecCameras.begin(), vecCameras.end(), this );
	if( it != vecCameras.end() )
		vecCameras.erase( it );
}

void RenderLight::Register()
{
	std::vector<RenderLight*>& vecLights = App::GetRenderer().m_Lights;

	if( std::find( vecLights.begin(), vecLights.end(), this ) == vecLights.end() )
		vecLights.push_back( this );
}

void RenderLight::Unregister()
{
	std::vector<RenderLight*>& vecLights = App::GetRenderer().m_Lights;

	auto it = std::find( vecLights.begin(), vecLights.end(), this );
	if( it != vecLights.end() )
		vecLights.erase( it );
}
