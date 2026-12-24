#pragma once

#include <core/math/shapes/convexHull.h>
#include <core/math/vector.h>
#include <core/physics/massProperties.h>

// A convex solid to collide with, in the space of its hull
class CollisionHull
{
public:
	// Note: The scale is applied to the corners, as a pose can only move and turn the hull
	explicit CollisionHull( const ConvexHull& hull, const Vec3& scale = Vec3::V_One );

	const ConvexHull& GetHull() const { return m_Hull; }

	const MassProperties& GetMass() const { return m_Mass; }

private:
	ConvexHull     m_Hull;
	MassProperties m_Mass;
};
