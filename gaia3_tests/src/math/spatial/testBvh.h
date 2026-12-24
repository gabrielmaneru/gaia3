#pragma once

#include <core/math/spatial/bvh.h>

// Note: Gives the tests access to the protected functions of Bvh
struct TestBvh : Bvh
{
	using Bvh::BoundsOverlap;
	using Bvh::GetInverseDirection;
	using Bvh::GetSurfaceArea;
	using Bvh::RaycastBounds;
};
