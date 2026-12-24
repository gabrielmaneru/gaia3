#pragma once

#include <core/system/types.h>

#include <string>
#include <vector>

// A clip of a BlendSpace, and the speed of the entity where it is seen alone
struct BlendPoint
{
	std::string clip;

	// Note: In m/s
	float value = 0.0f;

	// Note: How fast the clip plays at its value, so the same clip can be used for two of them
	float playSpeed = 1.0f;

	// Note: For clips with steps. Their first foot lands at the start, so they can be mixed at the same moment of the step. The others, like
	// standing, play in their own time
	bool bInStep = true;
};

// The clips that an entity uses to move, mixed by its speed. The points go from the lowest value to the highest
struct BlendSpace
{
	// Note: The points on both sides of a value, and how much of the second there is. They are the same one at a point and outside the list
	struct Mix
	{
		u32   first  = 0;
		u32   second = 0;
		float weight = 0.0f;
	};

	std::vector<BlendPoint> points;

	// Note: The least time from one point to the next, as a sudden change makes the legs jump. 0 doesn't limit it
	float secondsPerPoint = 0.2f;

	// Note: Asserts that there are points
	Mix GetMix( float value ) const;
};
