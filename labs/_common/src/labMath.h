#pragma once

#include <core/system/types.h>

#include <math.h>
#include <vector>

// Note: Whether no other value is smaller once all have three decimals, like the text that shows them. In a tie, all of them are the smallest
inline bool IsSmallestShown( const std::vector<float>& values, u32 index )
{
	constexpr float kDecimals = 1000.0f;
	for( const float value : values )
	{
		if( lroundf( value * kDecimals ) < lroundf( values[index] * kDecimals ) )
			return false;
	}
	return true;
}
