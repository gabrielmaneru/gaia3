#pragma once

#include <core/math/vector.h>
#include <core/physics/shapes/shapeFace.h>

class Collider;
struct RigidTransform;

// Note: The tangent of 2 degrees
constexpr float kRestingTilt = 0.035f;

// Note: The points a collider would rest on if it was pressed along direction: one for a sphere, two for a capsule or an edge, and all the
// corners of a face. All corners of a face are as far along direction, and a support point would only give one, so the direction is
// tilted to every side. Round shapes give the points of their middle. The points go counterclockwise seen from outside
void GetRestingPoints( const Collider& collider, const RigidTransform& pose, const Vec3& direction, ShapeFace& outPoints, float tilt = kRestingTilt );

// Note: The face that has those points, with its own normal. Returns false for an edge or a corner, or a face that looks another way
bool GetRestingFace( const Collider& collider, const RigidTransform& pose, const ShapeFace& points, ShapeFace& outFace );
