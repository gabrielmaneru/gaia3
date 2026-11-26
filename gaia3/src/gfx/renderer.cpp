#include "renderer.h"

#include <core/app.h>
#include <core/log.h>
#include <gfx/shader.h>

#include <glad/glad.h>

#include <algorithm>
#include <set>
#include <string_view>

namespace
{
constexpr const char* kShadowShaderName = "shadow";
constexpr const char* kPickShaderName   = "pick";

// Note: The dark grey behind everything the scene doesn't cover
const Color kClearColor = Color( 0.1f, 0.1f, 0.1f );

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
	case GL_DEBUG_SOURCE_API: return "API";
	case GL_DEBUG_SOURCE_WINDOW_SYSTEM: return "window system";
	case GL_DEBUG_SOURCE_SHADER_COMPILER: return "shader compiler";
	case GL_DEBUG_SOURCE_THIRD_PARTY: return "third party";
	case GL_DEBUG_SOURCE_APPLICATION: return "application";
	default: return "other";
	}
}

const char* GetDebugTypeName( GLenum type )
{
	switch( type )
	{
	case GL_DEBUG_TYPE_ERROR: return "error";
	case GL_DEBUG_TYPE_DEPRECATED_BEHAVIOR: return "deprecated behaviour";
	case GL_DEBUG_TYPE_UNDEFINED_BEHAVIOR: return "undefined behaviour";
	case GL_DEBUG_TYPE_PORTABILITY: return "portability";
	case GL_DEBUG_TYPE_PERFORMANCE: return "performance";
	default: return "other";
	}
}

// Note: Each message id is logged once, a mistake made every frame would fill the log otherwise
void APIENTRY OnOpenGLDebugMessage( GLenum source, GLenum type, GLuint id, GLenum severity, GLsizei length, const GLchar* message, const void* userParam )
{
	static std::set<GLuint> reportedIds;
	if( !reportedIds.insert( id ).second )
		return;

	const std::string_view text( message, static_cast<u64>( length ) );
	switch( severity )
	{
	case GL_DEBUG_SEVERITY_HIGH: GAIA_ERROR( "OpenGL {} {} {}: {}", GetDebugSourceName( source ), GetDebugTypeName( type ), id, text ); break;
	case GL_DEBUG_SEVERITY_MEDIUM: GAIA_WARN( "OpenGL {} {} {}: {}", GetDebugSourceName( source ), GetDebugTypeName( type ), id, text ); break;
	default: GAIA_INFO( "OpenGL {} {} {}: {}", GetDebugSourceName( source ), GetDebugTypeName( type ), id, text ); break;
	}
}

// Note: The driver reports errors and misuse as they happen. Notifications, like where a buffer was placed, are left out
void EnableDebugOutput()
{
	glEnable( GL_DEBUG_OUTPUT );

	// Note: Messages arrive inside the call that caused them, so a breakpoint in the callback shows who made it. Only in
	// debug contexts, as it slows the driver down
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

bool Renderer::Init( ProcAddressFn procAddressLoader, rect canvas )
{
	GAIA_ASSERT( procAddressLoader != nullptr );
	GAIA_ASSERT( canvas.x > 0 && canvas.y > 0 );

	if( !gladLoadGLLoader( reinterpret_cast<GLADloadproc>( procAddressLoader ) ) )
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

	// Note: Faces are counter-clockwise seen from their front, like the engine's models, and their backs aren't drawn.
	// Two-sided materials turn culling off while they draw, see MaterialEntry::Bind
	glEnable( GL_CULL_FACE );
	glCullFace( GL_BACK );
	glFrontFace( GL_CCW );

	return true;
}

void Renderer::Update( rect renderSize )
{
	if( !m_RenderTarget.Resize( renderSize ) )
	{
		GAIA_ERROR( "Renderer: failed to resize the render target to {}x{}", renderSize.x, renderSize.y );
		return;
	}

	// Note: Without a camera, view and projection stay identity
	DrawContext context;

	const RenderCamera* camera = GetCamera();
	if( camera != nullptr )
	{
		context.view           = camera->GetViewMatrix();
		context.projection     = camera->GetProjectionMatrix( renderSize );
		context.cameraPosition = Vec3( context.view.Inverse().col[3] );
	}

	context.lights     = GatherLights();
	context.drawMode   = m_DrawMode;
	context.bAlphaTest = m_bAlphaTest;

	DrawShadowMap( context );

	m_RenderTarget.Bind();
	glViewport( 0, 0, renderSize.x, renderSize.y );

	// Clear buffer
	glClearColor( kClearColor.r, kClearColor.g, kClearColor.b, kClearColor.a );
	glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );

	for( const Renderable* renderable : m_Renderables )
	{
		context.model = renderable->GetModelMatrix();
		renderable->Draw( context );
	}

	Framebuffer::Unbind();
}

void Renderer::DrawShadowMap( DrawContext& context )
{
	context.shadowLight = -1;
	context.shadowMap   = m_NoShadowMap.GetId();
	m_ShadowCaster      = nullptr;

	const int shadowLight = FindShadowLight( context.lights );
	if( !m_ShadowSettings.bEnabled || shadowLight < 0 )
		return;

	if( m_ShadowShader == nullptr )
	{
		m_ShadowShader = App::GetSession().GetResourceManager().FindResource<Shader>( kShadowShaderName, true );
		if( m_ShadowShader == nullptr )
		{
			// Note: Reported once, it is looked up again every frame in case it becomes available
			if( !m_bReportedShadowShader )
			{
				GAIA_ERROR( "Renderer: the {} shader is not available, drawing without shadows", kShadowShaderName );
				m_bReportedShadowShader = true;
			}
			return;
		}
	}

	if( !m_ShadowMap.Resize( m_ShadowSettings.mapSize ) )
		return;

	const LightParameters& light      = context.lights[shadowLight];
	const ShadowView       shadowView = FitShadowToBox( light.position, light.direction, light.shadowSize, light.shadowDepth, m_ShadowSettings.mapSize );

	// Note: GatherLights keeps the registration order, so the index is the same in m_Lights
	m_ShadowCaster = m_Lights[shadowLight];

	context.shadowLight        = shadowLight;
	context.shadowMatrix       = shadowView.viewProjection;
	context.shadowMap          = m_ShadowMap.GetDepthTexture();
	context.shadowDepthBias    = m_ShadowSettings.depthBias;
	context.shadowNormalOffset = m_ShadowSettings.normalBias * shadowView.texelWorldSize;

	// Note: No program stays current while the framebuffer changes. The last frame's colour program samples the shadow
	// map, which is now the target, and the shadow program would be recompiled for the colour framebuffer
	glUseProgram( 0 );
	m_ShadowMap.Bind();
	glViewport( 0, 0, static_cast<int>( m_ShadowSettings.mapSize ), static_cast<int>( m_ShadowSettings.mapSize ) );
	glClear( GL_DEPTH_BUFFER_BIT );

	// Note: Casters between the light and the shadow map's box are flattened onto its near side instead of cut away
	glEnable( GL_DEPTH_CLAMP );

	for( const Renderable* renderable : m_Renderables )
	{
		context.model = renderable->GetModelMatrix();
		renderable->DrawShadow( context, *m_ShadowShader );
	}

	glDisable( GL_DEPTH_CLAMP );
	glUseProgram( 0 );
	Framebuffer::Unbind();
}

PickResult Renderer::Pick( Vec2 pixel, int radius )
{
	const RenderCamera* camera = GetCamera();
	if( camera == nullptr )
		return {};

	if( m_PickShader == nullptr )
	{
		m_PickShader = App::GetSession().GetResourceManager().FindResource<Shader>( kPickShaderName, true );
		if( m_PickShader == nullptr )
		{
			// Note: Reported once, it is looked up again on every pick in case it becomes available
			if( !m_bReportedPickShader )
			{
				GAIA_ERROR( "Renderer: the {} shader is not available, clicks pick nothing", kPickShaderName );
				m_bReportedPickShader = true;
			}
			return {};
		}
	}

	// Note: The same size and camera as the image the click was on
	const rect size = m_RenderTarget.GetSize();
	if( !m_PickBuffer.Resize( size ) )
		return {};

	DrawContext context;
	context.view       = camera->GetViewMatrix();
	context.projection = camera->GetProjectionMatrix( size );
	context.bAlphaTest = m_bAlphaTest;

	// Note: No program stays current while the framebuffer changes, as for the shadow pass, or the colour program
	// would be recompiled for the pick pass's whole-number target
	glUseProgram( 0 );
	m_PickBuffer.BindAndClear();
	for( u64 i = 0; i < m_Renderables.size(); ++i )
	{
		// Note: 0 is left for nothing, so the first renderable is 1
		m_PickShader->Use();
		m_PickShader->SetUInt( "u_ObjectId", static_cast<u32>( i + 1 ) );

		context.model = m_Renderables[i]->GetModelMatrix();
		m_Renderables[i]->DrawPick( context, *m_PickShader );
	}
	glUseProgram( 0 );

	rect                         readSize = {};
	int                          centerX  = 0;
	int                          centerY  = 0;
	const std::vector<PickPixel> pixels   = m_PickBuffer.Read( static_cast<int>( pixel.x ), static_cast<int>( pixel.y ), radius, readSize, centerX, centerY );
	Framebuffer::Unbind();

	PickPixel hit;
	if( !PickBuffer::FindNearestHit( pixels, readSize, centerX, centerY, hit ) || hit.object > m_Renderables.size() )
		return {};

	return PickResult{ m_Renderables[hit.object - 1], hit.triangle };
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
	// Note: Warns once each time the limit is passed, not every frame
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
	m_Renderables.clear();
	m_Cameras.clear();
	m_Lights.clear();

	m_ShadowShader.reset();
	m_ShadowCaster = nullptr;
	m_ShadowMap.Destroy();
	m_NoShadowMap.Destroy();
	m_PickShader.reset();
	m_PickBuffer.Destroy();
	m_RenderTarget.Destroy();
}
