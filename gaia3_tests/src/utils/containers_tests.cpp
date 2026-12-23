#include "testHelpers.h"

#include <core/utils/containers.h>

#include <string>

TEST( ContainersTests, ContainsFindsOnlyTheValuesInTheList )
{
	const std::vector<std::string> names = { "wood", "steel" };
	EXPECT_TRUE( Contains( names, "steel" ) );
	EXPECT_FALSE( Contains( names, "stone" ) );
	EXPECT_FALSE( Contains( std::vector<int>(), 0 ) );
}

TEST( ContainersTests, IndexOfGivesTheFirstOneOrMinusOne )
{
	const std::vector<int> values = { 4, 7, 7, 9 };
	EXPECT_EQ( IndexOf( values, 4 ), 0 );
	EXPECT_EQ( IndexOf( values, 7 ), 1 );
	EXPECT_EQ( IndexOf( values, 5 ), -1 );
	EXPECT_EQ( IndexOf( std::vector<int>(), 5 ), -1 );
}

TEST( ContainersTests, SortUniqueLeavesEachValueOnceInOrder )
{
	std::vector<int> values = { 3, 1, 3, 2, 1 };
	SortUnique( values );
	EXPECT_EQ( values, ( std::vector<int>{ 1, 2, 3 } ) );

	std::vector<int> empty;
	SortUnique( empty );
	EXPECT_TRUE( empty.empty() );
}
