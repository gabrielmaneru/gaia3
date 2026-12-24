#include "renderer.h"

#include <core/gfx/material.h>
#include <core/gfx/shader.h>
#include <core/system/log.h>
#include <core/utils/containers.h>

#include <core/math/matrixTransforms.h>
#include <core/math/shapes/frustum.h>
#include <glad/glad.h>

#include <algorithm>
#include <cfloat>
#include <set>
#include <string_view>

namespace
{
void LogOpenGLInfo()
{
	auto getString = []( u32 name ) -> const char* {
		return reinterpret_cast<const char*>( glGetString( name ) );
	};

	auto getInteger = []( u32 name ) -> int {
		int value = 0;
		glGetIntegerv( name, &value );
		return value;
	};

	GAIA_INFO( "OpenGL vendor: {}", getString( GL_VENDOR ) );
	GAIA_INFO( "OpenGL renderer: {}", getString( GL_RENDERER ) );
	GAIA_INFO( "OpenGL version: {}", getString( GL_VERSION ) );
	GAIA_INFO( "GLSL version: {}", getString( GL_SHADING_LANGUAGE_VERSION ) );
	GAIA_INFO( "OpenGL extensions: {}", getInteger( GL_NUM_EXTENSIONS ) );
	GAIA_INFO( "OpenGL max texture size: {}", getInteger( GL_MAX_TEXTURE_SIZE ) );
	GAIA_INFO( "OpenGL max texture units: {}", getInteger( GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS ) );
	GAIA_INFO( "OpenGL max vertex attributes: {}", getInteger( GL_MAX_VERTEX_ATTRIBS ) );
	GAIA_INFO( "OpenGL max uniform block size: {}", getInteger( GL_MAX_UNIFORM_BLOCK_SIZE ) );
}

const char* GetDebugSourceName( GLenum source )
{
	switch( source )
	{
	case GL_DEBUG_SOURCE_API:
		return "API";
	case GL_DEBUG_SOURCE_WINDOW_SYSTEM:
		return "window system";
	case GL_DEBUG_SOURCE_SHADER_COMPILER:
		return "shader compiler";
	case GL_DEBUG_SOURCE_THIRD_PARTY:
		return "third party";
	case GL_DEBUG_SOURCE_APPLICATION:
		return "application";
	default:
		return "other";
	}
}

const char* GetDebugTypeName( GLenum type )
{
	switch( type )
	{
	case GL_DEBUG_TYPE_ERROR:
		return "error";
	case GL_DEBUG_TYPE_DEPRECATED_BEHAVIOR:
		return "deprecated behavior";
	case GL_DEBUG_TYPE_UNDEFINED_BEHAVIOR:
		return "undefined behavior";
	case GL_DEBUG_TYPE_PORTABILITY:
		return "portability";
	case GL_DEBUG_TYPE_PERFORMANCE:
		return "performance";
	default:
		return "other";
	}
}

// Note: Each message is only logged once, or one that repeats every frame would fill the log
void APIENTRY OnOpenGLDebugMessage( GLenum source, GLenum type, GLuint id, GLenum severity, GLsizei length, const GLchar* message, const void* userParam )
{
	static std::set<GLuint> reportedIds;
	if( !reportedIds.insert( id ).second )
		return;

	const std::string_view text( message, static_cast<u64>( length ) );
	switch( severity )
	{
	case GL_DEBUG_SEVERITY_HIGH:
		GAIA_ERROR( "OpenGL {} {} {}: {}", GetDebugSourceName( source ), GetDebugTypeName( type ), id, text );
		break;
	case GL_DEBUG_SEVERITY_MEDIUM:
		GAIA_WARN( "OpenGL {} {} {}: {}", GetDebugSourceName( source ), GetDebugTypeName( type ), id, text );
		break;
	default:
		GAIA_INFO( "OpenGL {} {} {}: {}", GetDebugSourceName( source ), GetDebugTypeName( type ), id, text );
		break;
	}
}

// Note: Notifications, like where a buffer was placed, are left out
void EnableDebugOutput()
{
	glEnable( GL_DEBUG_OUTPUT );

	// Note: Messages arrive inside the call that causes them, so a breakpoint shows which one it is
	int contextFlags = 0;
	glGetIntegerv( GL_CONTEXT_FLAGS, &contextFlags );
	const bool bDebugContext = ( contextFlags & GL_CONTEXT_FLAG_DEBUG_BIT ) != 0;
	if( bDebugContext )
	{
		glEnable( GL_DEBUG_OUTPUT_SYNCHRONOUS );
	}

	glDebugMessageCallback( OnOpenGLDebugMessage, nullptr );
	glDebugMessageControl( GL_DONT_CARE, GL_DONT_CARE, GL_DEBUG_SEVERITY_NOTIFICATION, 0, nullptr, GL_FALSE );

	GAIA_INFO( "OpenGL debug output: on, {} context", bDebugContext ? "debug" : "regular" );
}
} // namespace

bool Renderer::Init( ProcAddressFn procAddressLoaderFn, rect canvas )
{
	GAIA_ASSERT( procAddressLoaderFn != nullptr );
	GAIA_ASSERT( canvas.x > 0 && canvas.y > 0 );

	if( !gladLoadGLLoader( reinterpret_cast<GLADloadproc>( procAddressLoaderFn ) ) )
	{
		GAIA_ERROR( "Renderer init failed: GLAD loader initialization failed" );
		return false;
	}

	LogOpenGLInfo();
	EnableDebugOutput();

	if( !m_RenderTarget.Create( canvas ) )
	{
		GAIA_ERROR( "Renderer init failed: Failed to create the render target" );
		return false;
	}

	if( !m_NoShadowMap.Create( rect{ 1, 1 }, TextureProperties::V_ShadowMap ) )
	{
		GAIA_ERROR( "Renderer init failed: Failed to create the stand-in shadow map" );
		return false;
	}

	glEnable( GL_DEPTH_TEST );

	// Note: Two-sided materials turn culling off when they are bound, see MaterialEntry::BindMaterial
	glEnable( GL_CULL_FACE );
	glCullFace( GL_BACK );
	glFrontFace( GL_CCW );

	return true;
}

void Renderer::Render( rect renderSize )
{
	if( !m_RenderTarget.Resize( renderSize ) )
	{
		GAIA_ERROR( "Renderer: failed to resize the render target to {}x{}", renderSize.x, renderSize.y );
		return;
	}

	for( Renderable* renderable : m_Renderables )
	{
		if( renderable != nullptr )
		{
			renderable->PrepareDraw();
		}
	}
	UpdateTree();

	DrawContext context;

	const RenderCamera* camera = GetCamera();
	if( camera != nullptr )
	{
		context.view           = camera->GetViewMatrix();
		context.projection     = camera->GetProjectionMatrix( renderSize );
		context.cameraPosition = Vec3( Inverse( context.view ).col[3] );
	}

	context.lights     = GatherLights();
	context.drawMode   = GetDrawMode();
	context.bAlphaTest = IsAlphaTestEnabled();

	// Note: Every pass of the frame draws from this list
	Frustum    shadowFrustum;
	const bool bShadow = PrepareShadow( context, shadowFrustum );
	DrawList   drawList;
	BuildDrawList( context, bShadow ? &shadowFrustum : nullptr, drawList );
	for( u32 pass = 0; pass < static_cast<u32>( DrawPass::Count ); ++pass )
	{
		m_Editor_DrawStats[pass] = drawList.GetStats( static_cast<DrawPass>( pass ) );
	}
	if( bShadow )
	{
		DrawShadowPass( context, drawList );
	}

	m_RenderTarget.Bind();
	glViewport( 0, 0, renderSize.x, renderSize.y );

	// Note: What the scene doesn't cover keeps this color
	const Color clearColor = Color::V_Charcoal;
	glClearColor( clearColor.r, clearColor.g, clearColor.b, clearColor.a );
	glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );

	DrawQueues( context, drawList, DrawPass::Main );

	Framebuffer::Unbind();
}

bool Renderer::PrepareShadow( DrawContext& context, Frustum& outFrustum )
{
	context.shadowLight = -1;
	context.shadowMap   = m_NoShadowMap.GetId();
	m_ShadowCaster      = nullptr;

	const int shadowLight = FindShadowLight( context.lights );
	if( !GetShadowSettings().bEnabled || shadowLight < 0 || m_ShadowShader.GetPointer() == nullptr )
		return false;

	if( !m_ShadowMap.Resize( GetShadowSettings().mapSize ) )
		return false;

	const LightParameters& light      = context.lights[shadowLight];
	const ShadowView       shadowView = FitShadowToBox( light.position, light.direction, light.shadowSize, light.shadowDepth, GetShadowSettings().mapSize );

	// Note: GatherLights keeps the order of the lights, so the index is the same in m_Lights
	m_ShadowCaster = m_Lights[shadowLight];

	context.shadowLight        = shadowLight;
	context.shadowMatrix       = shadowView.viewProjection;
	context.shadowMap          = m_ShadowMap.GetDepthTexture();
	context.shadowDepthBias    = GetShadowSettings().depthBias;
	context.shadowNormalOffset = GetShadowSettings().normalBias * shadowView.texelWorldSize;

	// Note: The near side is left out, as depth clamp keeps the casters in front of it
	outFrustum                    = Frustum( shadowView.viewProjection );
	outFrustum.planes[4].distance = -FLT_MAX;
	return true;
}

void Renderer::BuildDrawList( const DrawContext& context, const Frustum* shadowFrustum, DrawList& outList )
{
	// Note: Each renderable is gathered once, with all the passes that see it. They go by handle, so the same scene always gives the same list
	std::vector<u32>               passMasks( m_Renderables.size(), 0 );
	std::vector<const Renderable*> visible;
	GatherVisible( Frustum( context.projection * context.view ), visible, m_Editor_CullStats.culled );
	m_Editor_CullStats.drawn = static_cast<u32>( visible.size() );
	for( const Renderable* renderable : visible )
	{
		passMasks[renderable->m_RenderHandle] |= DrawList::GetPassBit( DrawPass::Main );
	}

	m_Editor_CullStats.shadowDrawn  = 0;
	m_Editor_CullStats.shadowCulled = 0;
	if( shadowFrustum != nullptr )
	{
		GatherVisible( *shadowFrustum, visible, m_Editor_CullStats.shadowCulled );
		m_Editor_CullStats.shadowDrawn = static_cast<u32>( visible.size() );
		for( const Renderable* renderable : visible )
		{
			passMasks[renderable->m_RenderHandle] |= DrawList::GetPassBit( DrawPass::Shadow );
		}

		const LightParameters& light = context.lights[context.shadowLight];
		outList.SetView( DrawPass::Shadow, light.position, light.direction );
	}

	const Matrix44 cameraMatrix = Inverse( context.view );
	outList.SetView( DrawPass::Main, context.cameraPosition, -Vec3( cameraMatrix.col[2] ) );
	for( u32 handle = 0; handle < passMasks.size(); ++handle )
	{
		if( passMasks[handle] != 0 )
		{
			outList.Gather( *m_Renderables[handle], passMasks[handle] );
		}
	}
	outList.Sort();
}

void Renderer::DrawShadowPass( DrawContext& context, const DrawList& list )
{
	// Note: Unbinds the last program, as it samples the shadow map that is about to be drawn
	glUseProgram( 0 );
	m_ShadowMap.Bind();
	glViewport( 0, 0, static_cast<int>( GetShadowSettings().mapSize ), static_cast<int>( GetShadowSettings().mapSize ) );
	glClear( GL_DEPTH_BUFFER_BIT );

	// Note: Casters between the light and the box are flattened on its near side instead of cut away
	glEnable( GL_DEPTH_CLAMP );

	context.shadowShader = m_ShadowShader.GetPointer();
	DrawQueues( context, list, DrawPass::Shadow );
	context.shadowShader = nullptr;

	glDisable( GL_DEPTH_CLAMP );
	glUseProgram( 0 );
	Framebuffer::Unbind();
}

void Renderer::DrawQueues( DrawContext& context, const DrawList& list, DrawPass pass )
{
	// Note: Drawables with the same shader and material are next to each other, so each one is only bound when it changes
	const bool           bShadow          = pass == DrawPass::Shadow;
	const Shader*        previousShader   = nullptr;
	const MaterialEntry* previousMaterial = nullptr;
	for( u32 bucket = 0; bucket < static_cast<u32>( DrawBucket::Count ); ++bucket )
	{
		for( const u32 index : list.GetQueue( pass, static_cast<DrawBucket>( bucket ) ) )
		{
			const Drawable&      drawable = list.GetDrawables()[index];
			const MaterialEntry& material = *drawable.material;
			const Shader*        shader   = bShadow ? context.shadowShader : material.shader.GetPointer();
			if( shader == nullptr )
				continue;

			if( shader != previousShader )
			{
				if( bShadow )
				{
					MaterialEntry::BindSurfaceShader( *shader, context.shadowMatrix );
				}
				else
				{
					MaterialEntry::BindShader( context, *shader );
				}
				previousShader = shader;
			}

			if( &material != previousMaterial )
			{
				if( bShadow )
				{
					material.BindSurfaceMaterial( context, *shader );
				}
				else
				{
					material.BindMaterial( context );
				}
				previousMaterial = &material;
			}

			context.model = drawable.model;
			drawable.renderable->Draw( context, drawable, pass );
		}
	}
}

void Renderer::UpdateTree()
{
	for( Renderable* renderable : m_Renderables )
	{
		if( renderable == nullptr )
			continue;

		const BoundingBox bounds = renderable->GetWorldBoundingBox();
		u32&              leaf   = renderable->m_RenderLeaf;
		if( bounds.IsEmpty() )
		{
			if( leaf != Renderable::kNoHandle )
			{
				m_RenderableTree.Remove( leaf );
				leaf = Renderable::kNoHandle;
			}
		}
		else if( leaf == Renderable::kNoHandle )
		{
			leaf = m_RenderableTree.Add( bounds, renderable->m_RenderHandle );
		}
		else
		{
			m_RenderableTree.Move( leaf, bounds );
		}
	}
}

void Renderer::GatherVisible( const Frustum& frustum, std::vector<const Renderable*>& outVisible, u32& outCulled ) const
{
	outVisible.clear();
	for( const Renderable* renderable : m_Renderables )
	{
		if( renderable != nullptr && ( !IsCullingEnabled() || renderable->m_RenderLeaf == Renderable::kNoHandle ) )
		{
			outVisible.push_back( renderable );
		}
	}

	if( IsCullingEnabled() )
	{
		for( const u32 handle : m_RenderableTree.Query( frustum ) )
		{
			outVisible.push_back( m_Renderables[handle] );
		}
	}
	outCulled = m_RenderableCount - static_cast<u32>( outVisible.size() );
}
bool Renderer::RaycastWorld( const Ray& ray, float maxDistance, SceneRayHit& outHit ) const
{
	auto testRenderableFn = [&]( u32 handle, float& distance ) {
		const Renderable* renderable = m_Renderables[handle];
		RayHit            hit;
		u32               triangle = 0;
		if( !renderable->RaycastWorld( ray, distance, hit, triangle ) || hit.distance > distance )
			return false;

		distance = hit.distance;
		outHit   = SceneRayHit{ renderable, triangle, hit };
		return true;
	};
	return m_RenderableTree.Raycast( ray, maxDistance, testRenderableFn );
}

PickResult Renderer::Editor_Pick( Vec2 pixel, int radius )
{
	const RenderCamera* camera     = GetCamera();
	const Shader*       pickShader = m_Editor_PickShader.GetPointer();
	if( camera == nullptr || pickShader == nullptr )
		return {};

	const rect size = m_RenderTarget.GetSize();
	if( !m_Editor_PickBuffer.Resize( size ) )
		return {};

	DrawContext context;
	context.view       = camera->GetViewMatrix();
	context.projection = camera->GetProjectionMatrix( size );
	context.bAlphaTest = IsAlphaTestEnabled();

	// Note: Unbinds the last program, or the driver would recompile it for the integer target of the pick pass
	glUseProgram( 0 );
	m_Editor_PickBuffer.BindAndClear();
	for( const Renderable* renderable : m_Renderables )
	{
		if( renderable == nullptr )
			continue;

		// Note: 0 means no object, so each id is the handle plus one
		pickShader->Use();
		pickShader->SetUInt( "u_ObjectId", renderable->m_RenderHandle + 1 );

		context.model = renderable->GetModelMatrix();
		renderable->Editor_DrawPick( context, *pickShader );
	}
	glUseProgram( 0 );

	rect                         readSize = {};
	int                          centerX  = 0;
	int                          centerY  = 0;
	const std::vector<PickPixel> pixels   = m_Editor_PickBuffer.Read( static_cast<int>( pixel.x ), static_cast<int>( pixel.y ), radius, readSize, centerX, centerY );
	Framebuffer::Unbind();

	PickPixel hit;
	if( !PickBuffer::FindNearestHit( pixels, readSize, centerX, centerY, hit ) || GetRenderable( hit.object - 1 ) == nullptr )
		return {};

	return PickResult{ GetRenderable( hit.object - 1 ), hit.triangle };
}

int Renderer::FindShadowLight( const std::vector<LightParameters>& lights )
{
	for( u64 i = 0; i < lights.size(); ++i )
	{
		if( lights[i].type == LightType::Directional && lights[i].bCastShadows )
			return static_cast<int>( i );
	}

	return -1;
}

std::vector<LightParameters> Renderer::GatherLights()
{
	// Note: Only warns when the limit is first passed, not every frame
	const bool bOverLimit = m_Lights.size() > kMaxLights;
	if( bOverLimit && !m_bWarnedLightLimit )
	{
		GAIA_WARN( "Renderer: {} lights, only the first {} are used", m_Lights.size(), kMaxLights );
	}
	m_bWarnedLightLimit = bOverLimit;

	std::vector<LightParameters> lights;
	for( const RenderLight* light : m_Lights )
	{
		if( lights.size() == kMaxLights )
			break;

		lights.push_back( light->GetLightParameters() );
	}

	return lights;
}

void Renderer::PresentToWindow( rect canvas ) const
{
	m_RenderTarget.BlitToWindow( canvas );
}

void Renderer::Shutdown()
{
	for( Renderable* renderable : m_Renderables )
	{
		if( renderable != nullptr )
		{
			renderable->m_RenderHandle = Renderable::kNoHandle;
			renderable->m_RenderLeaf   = Renderable::kNoHandle;
		}
	}
	m_Renderables.clear();
	m_FreeHandles.clear();
	m_RenderableCount = 0;
	m_RenderableTree.Clear();
	m_Cameras.clear();
	m_Lights.clear();

	m_ShadowCaster = nullptr;
	m_ShadowMap.Destroy();
	m_NoShadowMap.Destroy();
	m_Editor_PickBuffer.Destroy();
	m_RenderTarget.Destroy();

	// Note: Their names stay, so starting again finds them
	m_ShadowShader.Release();
	m_Editor_PickShader.Release();
}

void Renderer::GetReferences( std::vector<ResourceRefBase*>& outReferences )
{
	outReferences.push_back( &m_ShadowShader );
}

void Renderer::Editor_GetReferences( std::vector<ResourceRefBase*>& outReferences )
{
	outReferences.push_back( &m_Editor_PickShader );
}

void Renderer::RegisterRenderable( Renderable& renderable )
{
	if( renderable.m_RenderHandle != Renderable::kNoHandle )
		return;

	if( m_FreeHandles.empty() )
	{
		renderable.m_RenderHandle = static_cast<u32>( m_Renderables.size() );
		m_Renderables.push_back( &renderable );
	}
	else
	{
		renderable.m_RenderHandle = m_FreeHandles.back();
		m_FreeHandles.pop_back();
		m_Renderables[renderable.m_RenderHandle] = &renderable;
	}
	++m_RenderableCount;
}

void Renderer::UnregisterRenderable( Renderable& renderable )
{
	if( renderable.m_RenderHandle == Renderable::kNoHandle )
		return;

	GAIA_ASSERT( GetRenderable( renderable.m_RenderHandle ) == &renderable );

	if( renderable.m_RenderLeaf != Renderable::kNoHandle )
	{
		m_RenderableTree.Remove( renderable.m_RenderLeaf );
	}
	m_Renderables[renderable.m_RenderHandle] = nullptr;
	m_FreeHandles.push_back( renderable.m_RenderHandle );
	--m_RenderableCount;

	renderable.m_RenderHandle = Renderable::kNoHandle;
	renderable.m_RenderLeaf   = Renderable::kNoHandle;
}

void Renderer::RegisterCamera( RenderCamera& camera )
{
	if( !Contains( m_Cameras, &camera ) )
	{
		m_Cameras.push_back( &camera );
	}
}

void Renderer::UnregisterCamera( RenderCamera& camera )
{
	std::erase( m_Cameras, &camera );
}

void Renderer::RegisterLight( RenderLight& light )
{
	if( !Contains( m_Lights, &light ) )
	{
		m_Lights.push_back( &light );
	}
}

void Renderer::UnregisterLight( RenderLight& light )
{
	std::erase( m_Lights, &light );
}
