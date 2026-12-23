#pragma once

#include <core/math/spatial/bvh.h>

// Note: Opens Bvh's protected helpers to the tests
struct TestBvh : Bvh
{
	using Bvh::BoundsOverlap;
	using Bvh::GetInverseDirection;
	using Bvh::GetSurfaceArea;
	using Bvh::RaycastBounds;
};
