#include "log.h"

#include <core/types.h>

#include <spdlog/sinks/stdout_color_sinks.h>

spdlog::logger& Log::GetLogger()
{
	// Note: Created on first use so logging works before App::Init and in the tests
	static shared<spdlog::logger> logger = []() {
		shared<spdlog::logger> newLogger = spdlog::stdout_color_mt( "gaia3" );
		newLogger->set_pattern( "[%T] [%^%l%$] %v" );
		newLogger->flush_on( spdlog::level::err );
		return newLogger;
	}();

	return *logger;
}

namespace
{
bool StopOnAssert( const char* condition, const char* file, int line )
{
	Log::GetLogger().critical( "Assertion failed: {} ({}:{})", condition, file, line );
	return true;
}

Log::AssertHandler s_AssertHandler = &StopOnAssert;
} // namespace

void Log::SetAssertHandler( AssertHandler handler )
{
	s_AssertHandler = handler != nullptr ? handler : &StopOnAssert;
}

bool Log::ReportAssert( const char* condition, const char* file, int line )
{
	return s_AssertHandler( condition, file, line );
}
