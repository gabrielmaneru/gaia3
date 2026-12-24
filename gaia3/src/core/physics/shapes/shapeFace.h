#pragma once

#include <core/math/vector.h>
#include <core/physics/shapes/supportPointInfo.h>
#include <core/system/types.h>

#include <vector>

// A flat side of a shape. The corners go counterclockwise seen from outside
struct ShapeFace
{
	std::vector<SupportPointInfo> corners;
	Vec3                          normal = Vec3::V_Up;

	// Note: After the last corner comes the first one again
	const Vec3& GetCorner( u64 corner ) const { return corners[corner % corners.size()].point; }
};
