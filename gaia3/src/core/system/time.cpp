#include "time.h"

#include <core/math/mathHelpers.h>

std::chrono::steady_clock::time_point Time::m_LastFrame;

float  Time::m_FrameTime  = 0.0f;
float  Time::m_FrameRate  = 0.0f;
u64    Time::m_FrameCount = 0;
double Time::m_Time       = 0.0;

float Time::m_RateTime   = 0.0f;
u64   Time::m_RateFrames = 0;

void Time::Start()
{
	m_LastFrame  = std::chrono::steady_clock::now();
	m_FrameTime  = 0.0f;
	m_FrameRate  = 0.0f;
	m_FrameCount = 0;
	m_Time       = 0.0;
	m_RateTime   = 0.0f;
	m_RateFrames = 0;
}

void Time::Update()
{
	const std::chrono::steady_clock::time_point now     = std::chrono::steady_clock::now();
	const float                                 seconds = std::chrono::duration<float>( now - m_LastFrame ).count();
	m_LastFrame                                         = now;

	Advance( seconds );
}

void Time::Advance( float seconds )
{
	m_FrameTime = Clamp( seconds, 0.0f, kMaxFrameTime );
	m_Time += static_cast<double>( m_FrameTime );
	++m_FrameCount;

	m_RateTime += m_FrameTime;
	++m_RateFrames;
	if( m_RateTime >= 1.0f )
	{
		m_FrameRate  = static_cast<float>( m_RateFrames ) / m_RateTime;
		m_RateTime   = 0.0f;
		m_RateFrames = 0;
	}
}
