#pragma once

#include <core/types.h>
#include <math/vector.h>
#include <physics/shapes/supportPointInfo.h>

#include <vector>

// A flat side of a shape, its corners counterclockwise seen from outside
struct ShapeFace
{
	std::vector<SupportPointInfo> corners;
	Vec3                          normal = Vec3::V_Up;

	// Note: Past the last corner is the first again
	const Vec3& GetCorner( u64 corner ) const { return corners[corner % corners.size()].point; }
};
