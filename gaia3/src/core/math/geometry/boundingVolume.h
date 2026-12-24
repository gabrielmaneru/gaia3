#pragma once

#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/sphere.h>
#include <core/math/vector.h>

#include <vector>

// Note: Spheres that hold every point, from the fastest and loosest to the slowest and tightest. Without points they give a sphere of
// radius 0 at the origin

// Note: Centered on the bounding box of the points, and as large as the farthest point
Sphere GetSphereBoxCenter( const std::vector<Vec3>& points );

// Note: Ritter's method. It starts from the two points farthest apart along the world's axes, and then grows for each point outside
Sphere GetSphereRitter( const std::vector<Vec3>& points );

// Note: Like Ritter's, but starts from the two points farthest apart along the direction in which the points spread the most
Sphere GetSpherePrincipalAxis( const std::vector<Vec3>& points );

// Note: Ericson's iterative refinement. It repeats Ritter's a few times from a slightly smaller sphere, with the points in a new order,
// and keeps the smallest result
Sphere GetSphereIterative( const std::vector<Vec3>& points );

// Note: Turned to the directions in which the points spread, with the largest half size first. If the box along the world's axes is
// smaller, it gives that one, as evenly spread points have no clear directions. Without points it gives a box without size at the origin
OrientedBox GetBoxPrincipalAxis( const std::vector<Vec3>& points );
