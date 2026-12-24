#pragma once

#include <core/math/shapes/orientedBox.h>
#include <core/math/vector.h>

#include <vector>

// Gathers points, and then fits an OrientedBox turned to how they spread. It starts empty
struct OrientedBoundingBox
{
	std::vector<Vec3> points;

	bool IsEmpty() const { return points.empty(); }

	void Add( const Vec3& point );
	void Add( const OrientedBoundingBox& box );

	// Note: The largest half size goes first. A size is 0 when the points are flat, on a line or a single one. Without points it gives a box
	// without size at the origin
	OrientedBox GetBox() const;
};
