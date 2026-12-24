#pragma once

#include <core/math/vector.h>
#include <core/system/types.h>

// The farthest point of a collider along a direction
struct SupportPointInfo
{
	Vec3 point = Vec3::V_Zero;

	// Note: The part of the collider that the point is on, like the index of a corner. Its meaning depends on the collider's type
	u32 feature = 0;
};
