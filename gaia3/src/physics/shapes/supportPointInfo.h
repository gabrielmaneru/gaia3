#pragma once

#include <core/types.h>
#include <math/vector.h>

// The farthest point of a collider along a direction
struct SupportPointInfo
{
	Vec3 point = Vec3::V_Zero;

	// Note: Which part of the collider it is on, like the number of a corner. Only the collider's type knows what it means
	u32 feature = 0;
};
