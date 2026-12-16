#pragma once

#include <math/shapes/convexHull.h>
#include <math/vector.h>
#include <physics/massProperties.h>

// A convex solid to collide with, around its center of mass and along the axes of its inertia
class CollisionHull
{
public:
	// Note: The scale is for good, as a pose only moves and turns it
	explicit CollisionHull( const ConvexHull& hull, const Vec3& scale = Vec3::V_One );

	const ConvexHull& GetHull() const { return m_Hull; }

	// Note: From the space the hull came in, scaled. Its center and axes are where this one's origin and axes were
	const MassProperties& GetMass() const { return m_Mass; }

private:
	ConvexHull     m_Hull;
	MassProperties m_Mass;
};
