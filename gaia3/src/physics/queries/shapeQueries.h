#pragma once

#include <math/geometry/raycast.h>
#include <math/rigidTransform.h>
#include <math/shapes/ray.h>
#include <math/vector.h>

struct ColliderShape;

// Note: Queries against one shape, centered where its pose puts it. As in contacts, only the front of a mesh is there

// Note: A ray that starts inside a shape hits at its origin, unless it is a mesh, which is hollow
bool RaycastShape( const Ray& ray, float maxDistance, const ColliderShape& shape, const RigidTransform& pose, RayHit& outHit );

// Note: How far the first shape gets along a unit direction, without turning, before it touches the second. If they
// already touch it hits at 0 when moving further in, and goes free when moving along or out. A mesh never moves, so it
// hits nothing
bool CastShape( const ColliderShape& first, const RigidTransform& firstPose, const Vec3& direction, float maxDistance, const ColliderShape& second, const RigidTransform& secondPose, RayHit& outHit );

bool ShapesTouch( const ColliderShape& first, const RigidTransform& firstPose, const ColliderShape& second, const RigidTransform& secondPose );
