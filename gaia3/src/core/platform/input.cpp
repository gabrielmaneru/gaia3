#include "input.h"

#include <core/system/log.h>

#include <GLFW/glfw3.h>

eInputState Input::m_KeyStates[(u16)eInputKeys::_KEY_COUNT]                    = {};
eInputState Input::m_MouseButtonStates[(u16)eInputMouseButtons::_BUTTON_COUNT] = {};

float Input::m_MouseX           = 0.0f;
float Input::m_MouseY           = 0.0f;
float Input::m_PrevMouseX       = 0.0f;
float Input::m_PrevMouseY       = 0.0f;
float Input::m_MouseDeltaX      = 0.0f;
float Input::m_MouseDeltaY      = 0.0f;
float Input::m_MouseWheel       = 0.0f;
bool  Input::m_HasMousePosition = false;

bool Input::m_bMouseCaptured    = false;
bool Input::m_bKeyboardCaptured = false;

bool Input::Init( GLFWwindow* windowHandle )
{
	GAIA_ASSERT( windowHandle != nullptr );

	glfwSetKeyCallback( windowHandle, &Input::KeyCallback );
	glfwSetCursorPosCallback( windowHandle, &Input::MousePositionCallback );
	glfwSetMouseButtonCallback( windowHandle, &Input::MouseButtonCallback );
	glfwSetScrollCallback( windowHandle, &Input::ScrollCallback );

	return true;
}

void Input::Update()
{
	m_MouseDeltaX = 0.0;
	m_MouseDeltaY = 0.0;
	m_MouseWheel  = 0.0;

	for( u16 i = 0; i < (u16)eInputKeys::_KEY_COUNT; i++ )
	{
		if( m_KeyStates[i] == eInputState::TRIGGERED )
			m_KeyStates[i] = eInputState::DOWN;
		else if( m_KeyStates[i] == eInputState::RELEASED )
			m_KeyStates[i] = eInputState::UP;
	}

	for( u16 i = 0; i < (u16)eInputMouseButtons::_BUTTON_COUNT; i++ )
	{
		if( m_MouseButtonStates[i] == eInputState::TRIGGERED )
			m_MouseButtonStates[i] = eInputState::DOWN;
		else if( m_MouseButtonStates[i] == eInputState::RELEASED )
			m_MouseButtonStates[i] = eInputState::UP;
	}
}

void Input::SetCaptured( bool bMouseCaptured, bool bKeyboardCaptured )
{
	m_bMouseCaptured    = bMouseCaptured;
	m_bKeyboardCaptured = bKeyboardCaptured;
}

eInputState Input::GetKeyState( eInputKeys inputKey )
{
	GAIA_ASSERT( (u16)inputKey < (u16)eInputKeys::_KEY_COUNT );
	return m_bKeyboardCaptured ? eInputState::UP : m_KeyStates[(u16)inputKey];
}

eInputState Input::GetMouseButtonState( eInputMouseButtons inputButton )
{
	GAIA_ASSERT( (u16)inputButton < (u16)eInputMouseButtons::_BUTTON_COUNT );
	return m_bMouseCaptured ? eInputState::UP : m_MouseButtonStates[(u16)inputButton];
}

bool Input::IsKeyDown( eInputKeys inputKey )
{
	const eInputState state = GetKeyState( inputKey );
	return state == eInputState::DOWN || state == eInputState::TRIGGERED;
}

bool Input::IsKeyUp( eInputKeys inputKey )
{
	const eInputState state = GetKeyState( inputKey );
	return state == eInputState::UP || state == eInputState::RELEASED;
}

bool Input::IsKeyTriggered( eInputKeys inputKey )
{
	return GetKeyState( inputKey ) == eInputState::TRIGGERED;
}

bool Input::IsKeyReleased( eInputKeys inputKey )
{
	return GetKeyState( inputKey ) == eInputState::RELEASED;
}

bool Input::IsMouseButtonDown( eInputMouseButtons inputButton )
{
	const eInputState state = GetMouseButtonState( inputButton );
	return state == eInputState::DOWN || state == eInputState::TRIGGERED;
}

bool Input::IsMouseButtonUp( eInputMouseButtons inputButton )
{
	const eInputState state = GetMouseButtonState( inputButton );
	return state == eInputState::UP || state == eInputState::RELEASED;
}

bool Input::IsMouseButtonTriggered( eInputMouseButtons inputButton )
{
	return GetMouseButtonState( inputButton ) == eInputState::TRIGGERED;
}

bool Input::IsMouseButtonReleased( eInputMouseButtons inputButton )
{
	return GetMouseButtonState( inputButton ) == eInputState::RELEASED;
}

void Input::KeyCallback( GLFWwindow* windowHandle, int key, int, int action, int )
{
	if( windowHandle == nullptr )
		return;

	// Note: GLFW gives GLFW_KEY_UNKNOWN for the keys it doesn't know, like some media keys
	if( key == GLFW_KEY_UNKNOWN )
		return;

	GAIA_ASSERT( (u16)key < (u16)eInputKeys::_KEY_COUNT );

	if( action == GLFW_PRESS )
		m_KeyStates[key] = eInputState::TRIGGERED;
	else if( action == GLFW_RELEASE )
		m_KeyStates[key] = eInputState::RELEASED;
}

void Input::MouseButtonCallback( GLFWwindow* windowHandle, int button, int action, int )
{
	if( windowHandle == nullptr )
		return;

	GAIA_ASSERT( (u16)button < (u16)eInputMouseButtons::_BUTTON_COUNT );

	if( action == GLFW_PRESS )
		m_MouseButtonStates[button] = eInputState::TRIGGERED;
	else if( action == GLFW_RELEASE )
		m_MouseButtonStates[button] = eInputState::RELEASED;
}

void Input::MousePositionCallback( GLFWwindow* windowHandle, double xPos, double yPos )
{
	if( windowHandle == nullptr )
		return;

	if( m_HasMousePosition == false )
	{
		m_PrevMouseX       = static_cast<float>( xPos );
		m_PrevMouseY       = static_cast<float>( yPos );
		m_HasMousePosition = true;
	}

	const float mouseX = static_cast<float>( xPos );
	const float mouseY = static_cast<float>( yPos );
	m_MouseX           = mouseX;
	m_MouseY           = mouseY;
	m_MouseDeltaX      = mouseX - m_PrevMouseX;
	m_MouseDeltaY      = m_PrevMouseY - mouseY;
	m_PrevMouseX       = mouseX;
	m_PrevMouseY       = mouseY;
}

void Input::ScrollCallback( GLFWwindow* windowHandle, double, double yOffset )
{
	if( windowHandle == nullptr )
		return;

	// Note: Added up, as a fast turn of the wheel can send several steps in a frame
	m_MouseWheel += static_cast<float>( yOffset );
}
