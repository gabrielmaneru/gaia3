#include "testHelpers.h"

#include <iostream>

TEST( LogTests, InfoWritesAnInfoMessage )
{
	LogCapture log;

	GAIA_INFO( "hello" );

	EXPECT_TRUE( log.Contains( "info: hello" ) );
}

TEST( LogTests, WarnWritesAWarningMessage )
{
	LogCapture log;

	GAIA_WARN( "careful" );

	EXPECT_TRUE( log.Contains( "warning: careful" ) );
}

TEST( LogTests, ErrorWritesAnErrorMessage )
{
	LogCapture log;

	GAIA_ERROR( "broken" );

	EXPECT_TRUE( log.Contains( "error: broken" ) );
}

TEST( LogTests, MessagesFormatTheirArguments )
{
	LogCapture        log;
	const std::string name = "cube";

	GAIA_INFO( "Loaded {} with {} faces", name, 6 );

	EXPECT_TRUE( log.Contains( "Loaded cube with 6 faces" ) );
}

TEST( LogTests, PassingAssertWritesNothing )
{
	LogCapture log;

	GAIA_ASSERT( 1 + 1 == 2 );

	EXPECT_TRUE( log.GetOutput().empty() );
}

TEST( LogTests, AMessageThatIsAlreadyWrittenKeepsItsBraces )
{
	LogCapture log;

	Log::Write( LogLevel::Info, "{} and {0}" );

	EXPECT_TRUE( log.Contains( "info: {} and {0}" ) );
}

TEST( LogTests, NobodyListensOnceItIsRemoved )
{
	{
		LogCapture log;
	}
	GAIA_INFO( "nobody" );

	LogCapture log;
	EXPECT_TRUE( log.GetOutput().empty() );
}

TEST( LogDeathTests, FailedAssertLogsACriticalMessageAndStops )
{
	// Note: Death tests only read stderr, and the engine's logger writes to stdout
	// Note: The handler of the tests never stops the program, so this uses the default one
	auto failAssert = []() {
		Log::SetAssertHandler( nullptr );
		Log::SetListener( []( LogLevel, std::string_view message ) { std::cerr << message << std::endl; } );
		GAIA_ASSERT( 1 + 1 == 3 );
	};

	EXPECT_DEATH( failAssert(), "Assertion failed: 1 \\+ 1 == 3 \\(.*log_tests\\.cpp:\\d+\\)" );
}

TEST( LogTests, AnExpectedAssertIsSkippedAndTheCodeCarriesOn )
{
	bool bCarriedOn = false;
	{
		ExpectAsserts expected( 1 );
		GAIA_ASSERT( 1 + 1 == 3 );
		bCarriedOn = true;
	}
	EXPECT_TRUE( bCarriedOn );
}

TEST( LogTests, AnAssertHandlerCanLetTheProgramCarryOn )
{
	static int failures = 0;
	Log::SetAssertHandler( []( const char*, const char*, int ) {
		++failures;
		return false;
	} );

	GAIA_ASSERT( 1 + 1 == 3 );
	GAIA_ASSERT( 1 + 1 == 2 );

	Log::SetAssertHandler( &HandleTestAssert );
	EXPECT_EQ( failures, 1 );
}
