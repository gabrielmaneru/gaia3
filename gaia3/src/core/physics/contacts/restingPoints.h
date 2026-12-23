#pragma once

#include <core/math/vector.h>
#include <core/physics/shapes/shapeFace.h>

class Collider;
struct RigidTransform;

// Note: The tangent of 2 degrees
constexpr float kRestingTilt = 0.035f;

// Note: The points a collider would rest on if it was pressed along direction: one for a sphere, two for a capsule or an edge lying
// across it, and all the corners of a face. Only from its support points, so a round one gives its middle's. They turn
// counterclockwise seen from outside, and the normal is the direction. Straight along it every corner of a face is as far and only
// one would be found, so the direction is tilted to all sides
void GetRestingPoints( const Collider& collider, const RigidTransform& pose, const Vec3& direction, ShapeFace& outPoints, float tilt = kRestingTilt );

// Note: The face those points are on, with its own normal. False when it is an edge, a corner, or looks another way
bool GetRestingFace( const Collider& collider, const RigidTransform& pose, const ShapeFace& points, ShapeFace& outFace );
