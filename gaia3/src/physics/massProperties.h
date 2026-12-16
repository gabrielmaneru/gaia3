#pragma once

#include <math/quaternion.h>
#include <math/vector.h>

#include <vector>

class ConvexHull;

// How a solid as heavy everywhere turns. Its axes are the ones it can spin around without wobbling
struct MassProperties
{
	float volume = 0.0f;
	Vec3  center = Vec3::V_Zero;
	Quat  axes;

	// Note: How hard it is to turn around each of its axes, for a mass of 1
	Vec3 inertia = Vec3::V_One;
};

// Note: Of all the pieces as one solid, where they overlap counts twice
MassProperties GetMassProperties( const std::vector<ConvexHull>& pieces );

// Note: How hard a solid box is to turn around each axis through its center
Vec3 GetBoxInertia( const Vec3& halfSize, float mass );
