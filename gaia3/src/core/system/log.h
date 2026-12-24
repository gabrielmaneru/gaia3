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

	// Note: Gets every message after it is written, like for the tests. Null removes it
	using Listener = void ( * )( LogLevel level, std::string_view message );
	static void SetListener( Listener listener );

	// Note: Returns true to stop the program. The default handler logs the failure and stops, and the tests count the ones they expect
	using AssertHandler = bool ( * )( const char* condition, const char* file, int line );

	// Note: Null goes back to the default handler
	static void SetAssertHandler( AssertHandler handler );

	static bool ReportAssert( const char* condition, const char* file, int line );
};

// Messages use the syntax of std::format, like GAIA_INFO( "Loaded {} in {}ms", name, time ). INFO is for normal progress, WARN for a problem
// whose result can still be used, and ERROR for an operation that failed. ASSERT is for something the caller should never do, and stops the
// program in every build. In Debug it hits a breakpoint first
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
