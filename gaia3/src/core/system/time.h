#pragma once

#include <core/system/types.h>

#include <chrono>

// The app's clock. App starts it, and updates it at the start of every frame
class Time
{
public:
	Time() = delete;

	static void Start();
	static void Update();

	// Note: Adds seconds to the clock, up to kMaxFrameTime. Update calls it with the time that has passed
	static void Advance( float seconds );

	// Note: Longer frames are cut to this, so a stall doesn't make the animation jump
	static constexpr float kMaxFrameTime = 0.1f;

	// Note: Seconds since the previous frame
	static float GetFrameTime() { return m_FrameTime; }

	// Note: The frames of the last second. It is 0 during the first one
	static float GetFrameRate() { return m_FrameRate; }

	// Note: The frames since Start, with the current one
	static u64 GetFrameCount() { return m_FrameCount; }

	// Note: The seconds since Start, as the sum of the frame times
	static double GetTime() { return m_Time; }

private:
	static std::chrono::steady_clock::time_point m_LastFrame;

	static float  m_FrameTime;
	static float  m_FrameRate;
	static u64    m_FrameCount;
	static double m_Time;

	static float m_RateTime;
	static u64   m_RateFrames;
};
