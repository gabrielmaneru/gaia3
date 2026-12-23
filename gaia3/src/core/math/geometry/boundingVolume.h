#pragma once

#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/sphere.h>
#include <core/math/vector.h>

#include <vector>

// Note: Spheres holding every point, from the quickest and loosest to the slowest and tightest. No points give a
// sphere of no size at the origin

// Note: Centered on the points' bounding box, reaching the farthest point
Sphere GetSphereBoxCenter( const std::vector<Vec3>& points );

// Note: Starts from the farthest apart of the points at each end of the world's axes, then grows to each point
// outside it, just enough to hold it and the old sphere
Sphere GetSphereRitter( const std::vector<Vec3>& points );

// Note: Like Ritter's, starting from the points at each end of the direction they spread the most along
Sphere GetSpherePrincipalAxis( const std::vector<Vec3>& points );

// Note: Ritter's, then a few times shrunk a little and grown back over the points in a new order, keeping the
// smallest (Ericson's iterative refinement). Never larger than Ritter's
Sphere GetSphereIterative( const std::vector<Vec3>& points );

// Note: Along the directions the points spread the most to the least, largest half size first. When the world's axes
// give a smaller box they are kept instead, as points spreading evenly leave the axes free to turn. No points give
// a box of no size at the origin
OrientedBox GetBoxPrincipalAxis( const std::vector<Vec3>& points );
