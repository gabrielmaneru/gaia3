#pragma once

#include <core/math/quaternion.h>
#include <core/math/vector.h>

#include <vector>

class ConvexHull;

// How the mass of a solid is spread. The inertia axes are the ones it can spin around without wobbling
struct MassProperties
{
	float volume   = 0.0f;
	Vec3  centroid = Vec3::V_Zero;
	Quat  axes;

	// Note: How hard it is to turn around each of the axes, for a mass of 1
	Vec3 inertia = Vec3::V_One;
};

// Note: For several hulls as one solid. Where they overlap, the mass counts twice
MassProperties GetMassProperties( const std::vector<ConvexHull>& shapes );

// Note: For several solids as one, all given in the same space. Where they overlap, the mass counts twice
MassProperties CombineMassProperties( const std::vector<MassProperties>& solids );

// Note: For a solid box around its center
MassProperties GetBoxMassProperties( const Vec3& halfSize );
