#pragma once

#include <core/system/types.h>

#include <chrono>

// The app's frame clock, App starts it and updates it once at the start of every frame
class Time
{
public:
	Time() = delete;

	static void Start();
	static void Update();

	// Note: Moves the clock on by seconds, at most kMaxFrameTime, as Update does with the time measured
	static void Advance( float seconds );

	// Note: At most kMaxFrameTime so a stall doesn't jump animation ahead
	static constexpr float kMaxFrameTime = 0.1f;

	// Note: Seconds since the previous frame
	static float GetFrameTime() { return m_FrameTime; }

	// Note: Frames per second over the last second, 0 until a second has passed
	static float GetFrameRate() { return m_FrameRate; }

	// Note: Frames since Start, the current one included
	static u64 GetFrameCount() { return m_FrameCount; }

	// Note: Seconds since Start, adding up the frame times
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
