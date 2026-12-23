#pragma once

#include <core/math/shapes/orientedBox.h>
#include <core/math/vector.h>

#include <vector>

// Note: Gathers points, then fits an OrientedBox turned to their spread. Starts empty
struct OrientedBoundingBox
{
	std::vector<Vec3> points;

	bool IsEmpty() const { return points.empty(); }

	void Add( const Vec3& point );
	void Add( const OrientedBoundingBox& box );

	// Note: Largest half size first, a size can be zero for flat points, a line or a single point. An empty box gives a
	// box of no size at the origin
	OrientedBox GetBox() const;
};
