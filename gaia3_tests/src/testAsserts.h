#pragma once

#include <gtest/gtest.h>

#include <core/system/log.h>

// Tests never stop on a failed GAIA_ASSERT: one a test expects is skipped, any other fails the test and the code
// carries on. Including this header installs that handler before any test runs
inline int g_ExpectedAsserts = 0;

inline bool HandleTestAssert( const char* condition, const char* file, int line )
{
	if( g_ExpectedAsserts > 0 )
	{
		--g_ExpectedAsserts;
		return false;
	}

	ADD_FAILURE_AT( file, line ) << "Assertion failed: " << condition;
	return false;
}

inline const bool g_TestAssertHandlerInstalled = []() {
	Log::SetAssertHandler( &HandleTestAssert );
	return true;
}();

// Note: Expects exactly count failed asserts before it goes out of scope
class ExpectAsserts
{
public:
	explicit ExpectAsserts( int count )
	    : m_Count( count )
	{
		g_ExpectedAsserts = count;
	}

	~ExpectAsserts()
	{
		EXPECT_EQ( g_ExpectedAsserts, 0 ) << "expected " << m_Count << " failed asserts, " << g_ExpectedAsserts << " didn't happen";
		g_ExpectedAsserts = 0;
	}

	ExpectAsserts( const ExpectAsserts& )            = delete;
	ExpectAsserts& operator=( const ExpectAsserts& ) = delete;

private:
	int m_Count = 0;
};
