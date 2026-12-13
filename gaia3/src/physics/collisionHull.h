#pragma once

#include <math/boundingBox.h>
#include <math/shapes/convexHull.h>
#include <math/vector.h>
#include <physics/massProperties.h>

#include <vector>

// A solid made of convex pieces to collide with, around its center of mass and along the axes of its inertia
class CollisionHull
{
public:
	// Note: The scale is for good, as a pose only moves and turns it
	explicit CollisionHull( const std::vector<ConvexHull>& pieces, const Vec3& scale = Vec3::V_One );

	const std::vector<ConvexHull>& GetPieces() const { return m_Pieces; }

	// Note: From the space the pieces came in, scaled. Its center and axes are where this one's origin and axes were
	const MassProperties& GetMass() const { return m_Mass; }
	const BoundingBox&    GetBounds() const { return m_Bounds; }

private:
	std::vector<ConvexHull> m_Pieces;
	MassProperties          m_Mass;
	BoundingBox             m_Bounds;
};
