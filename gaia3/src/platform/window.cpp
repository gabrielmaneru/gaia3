#include "window.h"

#include <core/log.h>

#include <GLFW/glfw3.h>

Window* Window::s_Instance = nullptr;

bool Window::Init( std::string_view title, rect canvas )
{
	s_Instance = this;

	if( !glfwInit() )
	{
		GAIA_ERROR( "Failed to initialize GLFW" );
		m_WindowHandle = nullptr;
		return false;
	}

	// Request an OpenGL 4.6 core profile context
	glfwWindowHint( GLFW_CONTEXT_VERSION_MAJOR, 4 );
	glfwWindowHint( GLFW_CONTEXT_VERSION_MINOR, 6 );
	glfwWindowHint( GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE );

#if !defined( NDEBUG )
	// Note: The driver checks more and reports more through debug output, at some cost, so only in Debug builds
	glfwWindowHint( GLFW_OPENGL_DEBUG_CONTEXT, GLFW_TRUE );
#endif

	m_WindowHandle = glfwCreateWindow( canvas.x, canvas.y, title.data(), nullptr, nullptr );
	if( m_WindowHandle == nullptr )
	{
		GAIA_ERROR( "Failed to create GLFW window" );
		glfwTerminate();
		return false;
	}

	glfwMakeContextCurrent( m_WindowHandle );
	glfwSetWindowSizeCallback( m_WindowHandle, &Window::OnWindowSizeChanged );

	int currentWidth  = 0;
	int currentHeight = 0;
	glfwGetWindowSize( m_WindowHandle, &currentWidth, &currentHeight );
	m_Canvas.x = currentWidth > 0 ? currentWidth : 1;
	m_Canvas.y = currentHeight > 0 ? currentHeight : 1;

	GAIA_INFO( "GLFW version: {}", glfwGetVersionString() );
	GAIA_INFO( "Window created: {}x{}, display scale {}", m_Canvas.x, m_Canvas.y, GetContentScale() );

	SetVSyncEnabled( true );
	return true;
}

float Window::GetContentScale() const
{
	if( m_WindowHandle == nullptr )
		return 1.0f;

	float scaleX = 1.0f;
	float scaleY = 1.0f;
	glfwGetWindowContentScale( m_WindowHandle, &scaleX, &scaleY );
	return scaleX;
}

void Window::Update()
{
	if( m_WindowHandle == nullptr )
		return;

	// Present and poll events. If you're not using OpenGL, remove SwapBuffers.
	glfwSwapBuffers( m_WindowHandle );
	glfwPollEvents();
}

void Window::Shutdown()
{
	if( m_WindowHandle != nullptr )
	{
		glfwDestroyWindow( m_WindowHandle );
		m_WindowHandle = nullptr;
	}

	if( s_Instance == this )
		s_Instance = nullptr;

	glfwTerminate();
}

ProcAddressFn Window::GetProcAddressLoader()
{
	return reinterpret_cast<ProcAddressFn>( glfwGetProcAddress );
}

void Window::SetVSyncEnabled( bool val )
{
	if( val != m_bIsVSyncEnabled )
	{
		if( val )
		{
			glfwSwapInterval( 1 );
		}
		else
		{
			glfwSwapInterval( 0 );
		}
		m_bIsVSyncEnabled = val;
	}
}

bool Window::ShouldClose() const
{
	return m_WindowHandle != nullptr ? glfwWindowShouldClose( m_WindowHandle ) : true;
}

void Window::OnWindowSizeChanged( GLFWwindow* window, int width, int height )
{
	if( window == nullptr || s_Instance == nullptr )
		return;

	s_Instance->m_Canvas.x = width;
	s_Instance->m_Canvas.y = height;
}
