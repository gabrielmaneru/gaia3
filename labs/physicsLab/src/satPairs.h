#pragma once

#include <core/math/rigidTransform.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

// Two boxes that touch in one of the ways that boxes can
struct SatPair
{
	const char* name = "";

	Vec3 firstHalfSize  = Vec3::V_One;
	Vec3 secondHalfSize = Vec3::V_One;

	// Note: The first box is at the origin, and the second one is where they are closest
	Quat           firstRotation = Quat::V_Identity;
	RigidTransform secondPose;

	// Note: At the closest place
	u32 pointCount = 0;
};

std::vector<SatPair> MakeSatPairs();
