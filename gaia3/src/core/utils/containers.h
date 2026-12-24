#pragma once

#include <core/system/types.h>

#include <algorithm>
#include <vector>

template <typename T, typename TValue>
bool Contains( const std::vector<T>& list, const TValue& value )
{
	for( const T& item : list )
	{
		if( item == value )
			return true;
	}
	return false;
}

// Note: Returns -1 when the value isn't in the list
template <typename T, typename TValue>
int IndexOf( const std::vector<T>& list, const TValue& value )
{
	for( u64 i = 0; i < list.size(); ++i )
	{
		if( list[i] == value )
			return static_cast<int>( i );
	}
	return -1;
}

// Note: Sorts the list and removes the repeated values
template <typename T>
void SortUnique( std::vector<T>& list )
{
	std::sort( list.begin(), list.end() );
	list.erase( std::unique( list.begin(), list.end() ), list.end() );
}
