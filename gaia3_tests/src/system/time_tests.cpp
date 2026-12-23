#include "testHelpers.h"

#include <core/system/time.h>

// Note: Time is shared by every test, so each one starts it again when done
TEST( TimeTests, AdvancingCountsTheFrameAndAddsItsTime )
{
	Time::Start();
	EXPECT_EQ( Time::GetFrameCount(), 0u );
	EXPECT_FLOAT_EQ( Time::GetFrameTime(), 0.0f );

	Time::Advance( 0.016f );
	Time::Advance( 0.016f );
	EXPECT_EQ( Time::GetFrameCount(), 2u );
	EXPECT_FLOAT_EQ( Time::GetFrameTime(), 0.016f );
	EXPECT_NEAR( Time::GetTime(), 0.032, 1e-6 );

	Time::Start();
}

TEST( TimeTests, AStallIsCappedAndTimeNeverGoesBack )
{
	Time::Start();

	Time::Advance( 5.0f );
	EXPECT_FLOAT_EQ( Time::GetFrameTime(), Time::kMaxFrameTime );

	Time::Advance( -1.0f );
	EXPECT_FLOAT_EQ( Time::GetFrameTime(), 0.0f );
	EXPECT_NEAR( Time::GetTime(), Time::kMaxFrameTime, 1e-6 );

	Time::Start();
}

TEST( TimeTests, TheFrameRateIsMeasuredOverASecond )
{
	Time::Start();

	for( int frame = 0; frame < 15; ++frame )
	{
		Time::Advance( 0.0625f );
	}
	EXPECT_FLOAT_EQ( Time::GetFrameRate(), 0.0f );

	Time::Advance( 0.0625f );
	EXPECT_FLOAT_EQ( Time::GetFrameRate(), 16.0f );

	Time::Start();
}

TEST( TimeTests, UpdateMeasuresTheClock )
{
	Time::Start();
	Time::Update();
	EXPECT_EQ( Time::GetFrameCount(), 1u );
	EXPECT_GE( Time::GetFrameTime(), 0.0f );
	EXPECT_LE( Time::GetFrameTime(), Time::kMaxFrameTime );

	Time::Start();
}
