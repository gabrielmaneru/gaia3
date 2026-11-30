#pragma once

#include <spdlog/spdlog.h>

#include <cstdlib>

class Log
{
public:
	static spdlog::logger& GetLogger();

	// Note: Returns true to stop the program, the default logs the failure and does, tests count the ones they expect
	using AssertHandler = bool ( * )( const char* condition, const char* file, int line );

	// Note: Null goes back to the default
	static void SetAssertHandler( AssertHandler handler );

	static bool ReportAssert( const char* condition, const char* file, int line );
};

// Messages use fmt syntax, like GAIA_INFO( "Loaded {} in {}ms", name, time ). INFO reports normal progress, WARN
// something wrong whose result is still usable, ERROR a failed operation the caller gets false for, and
// ASSERT input the caller should never pass, it stops the program in every build, Debug hits a breakpoint first
#define GAIA_INFO( ... ) ::Log::GetLogger().info( __VA_ARGS__ )
#define GAIA_WARN( ... ) ::Log::GetLogger().warn( __VA_ARGS__ )
#define GAIA_ERROR( ... ) ::Log::GetLogger().error( __VA_ARGS__ )

#if defined( NDEBUG )
#define GAIA_DEBUG_BREAK() ( (void)0 )
#elif defined( _WIN32 )
#include <intrin.h>
#define GAIA_DEBUG_BREAK() __debugbreak()
#else
#include <csignal>
#define GAIA_DEBUG_BREAK() raise( SIGTRAP )
#endif

#define GAIA_ASSERT( condition )                                                      \
	do                                                                                \
	{                                                                                 \
		if( !( condition ) && ::Log::ReportAssert( #condition, __FILE__, __LINE__ ) ) \
		{                                                                             \
			GAIA_DEBUG_BREAK();                                                       \
			std::abort();                                                             \
		}                                                                             \
	} while( false )
