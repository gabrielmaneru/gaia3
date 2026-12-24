#include "log.h"

#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

namespace
{
// Note: Created by the first message, so the log also works before App::Init and in the tests
spdlog::logger& GetLogger()
{
	static shared<spdlog::logger> logger = []() {
		shared<spdlog::logger> newLogger = spdlog::stdout_color_mt( "gaia3" );
		newLogger->set_pattern( "[%T] [%^%l%$] %v" );
		newLogger->flush_on( spdlog::level::err );
		return newLogger;
	}();

	return *logger;
}

spdlog::level::level_enum GetSpdlogLevel( LogLevel level )
{
	switch( level )
	{
	case LogLevel::Warning:
		return spdlog::level::warn;
	case LogLevel::Error:
		return spdlog::level::err;
	case LogLevel::Critical:
		return spdlog::level::critical;
	default:
		return spdlog::level::info;
	}
}

bool StopOnAssert( const char* condition, const char* file, int line )
{
	Log::Write( LogLevel::Critical, std::format( "Assertion failed: {} ({}:{})", condition, file, line ) );
	return true;
}

Log::Listener      s_Listener      = nullptr;
Log::AssertHandler s_AssertHandler = &StopOnAssert;
} // namespace

void Log::Write( LogLevel level, std::string_view message )
{
	GetLogger().log( GetSpdlogLevel( level ), message );
	if( s_Listener != nullptr )
	{
		s_Listener( level, message );
	}
}

void Log::SetListener( Listener listener )
{
	s_Listener = listener;
}

void Log::SetAssertHandler( AssertHandler handler )
{
	s_AssertHandler = handler != nullptr ? handler : &StopOnAssert;
}

bool Log::ReportAssert( const char* condition, const char* file, int line )
{
	return s_AssertHandler( condition, file, line );
}
