#pragma once

#include <core/system/types.h>

#include <cstdlib>
#include <format>
#include <string_view>

enum class LogLevel : u8
{
	Info,
	Warning,
	Error,
	Critical
};

class Log
{
public:
	static void Write( LogLevel level, std::string_view message );

	// Note: Given every message once it is written, like for the tests. Null for none
	using Listener = void ( * )( LogLevel level, std::string_view message );
	static void SetListener( Listener listener );

	// Note: Returns true to stop the program, the default logs the failure and does, tests count the ones they expect
	using AssertHandler = bool ( * )( const char* condition, const char* file, int line );

	// Note: Null goes back to the default
	static void SetAssertHandler( AssertHandler handler );

	static bool ReportAssert( const char* condition, const char* file, int line );
};

// Messages use the syntax of std::format, like GAIA_INFO( "Loaded {} in {}ms", name, time ). INFO reports normal progress, WARN
// something wrong whose result is still usable, ERROR a failed operation the caller gets false for, and
// ASSERT input the caller should never pass, it stops the program in every build, Debug hits a breakpoint first
#define GAIA_INFO( ... ) ::Log::Write( ::LogLevel::Info, std::format( __VA_ARGS__ ) )
#define GAIA_WARN( ... ) ::Log::Write( ::LogLevel::Warning, std::format( __VA_ARGS__ ) )
#define GAIA_ERROR( ... ) ::Log::Write( ::LogLevel::Error, std::format( __VA_ARGS__ ) )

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
