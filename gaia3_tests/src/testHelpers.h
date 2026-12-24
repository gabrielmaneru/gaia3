#pragma once

#include "testAsserts.h"

#include <gtest/gtest.h>

#include <core/system/log.h>
#include <core/system/types.h>

#include <filesystem>
#include <format>
#include <fstream>
#include <string>
#include <string_view>

// Note: Keeps each message as a line with "level: message". Only one can exist at a time
class LogCapture
{
public:
	LogCapture()
	{
		s_Output.clear();
		Log::SetListener( &OnMessage );
	}

	~LogCapture() { Log::SetListener( nullptr ); }

	std::string GetOutput() const { return s_Output; }
	bool        Contains( std::string_view text ) const { return s_Output.find( text ) != std::string::npos; }

private:
	static void OnMessage( LogLevel level, std::string_view message )
	{
		static const char* const kLevelNames[] = { "info", "warning", "error", "critical" };
		s_Output += std::format( "{}: {}\n", kLevelNames[static_cast<u32>( level )], message );
	}

	static inline std::string s_Output;
};

// Note: The folder has the name of the running test, so tests that run at the same time never share one
class ScopedTempDir
{
public:
	ScopedTempDir()
	{
		const testing::TestInfo* testInfo = testing::UnitTest::GetInstance()->current_test_info();

		m_Path = std::filesystem::temp_directory_path() / ( std::string( "gaia3_tests_" ) + testInfo->test_suite_name() + "_" + testInfo->name() );
		std::filesystem::remove_all( m_Path );
		std::filesystem::create_directories( m_Path );
	}

	~ScopedTempDir()
	{
		std::error_code ec;
		std::filesystem::remove_all( m_Path, ec );
	}

	std::string GetPath() const { return m_Path.string(); }
	std::string PathTo( std::string_view fileName ) const { return ( m_Path / fileName ).string(); }

	std::string Write( std::string_view fileName, std::string_view text ) const
	{
		const std::filesystem::path filePath = m_Path / fileName;
		std::filesystem::create_directories( filePath.parent_path() );

		std::ofstream file( filePath, std::ios::binary );
		file << text;
		return filePath.string();
	}

private:
	std::filesystem::path m_Path;
};
