#pragma once

#include <core/math/quaternion.h>
#include <core/math/vector.h>

#include <vector>

class ConvexHull;

// How a solid as heavy everywhere turns. Its axes are the ones it can spin around without wobbling
struct MassProperties
{
	float volume   = 0.0f;
	Vec3  centroid = Vec3::V_Zero;
	Quat  axes;

	// Note: How hard it is to turn around each of its axes, for a mass of 1
	Vec3 inertia = Vec3::V_One;
};

// Note: Of all the shapes as one solid, where they overlap counts twice
MassProperties GetMassProperties( const std::vector<ConvexHull>& shapes );

// Note: Of several solids as one, each with its own in the same space. Where they overlap counts twice too
MassProperties CombineMassProperties( const std::vector<MassProperties>& solids );

// Note: Of a solid box around its center
MassProperties GetBoxMassProperties( const Vec3& halfSize );
