#pragma once

#include <core/physics/contacts/contactManifold.h>

#include <vector>

class Collider;
struct RigidTransform;

// Note: Adds one manifold for each direction a solid collider touches a surface from. One with its center behind a triangle
// doesn't touch it, and the edges inside a flat surface count as the surface, so nothing catches on them. The second feature of
// each point says which triangle made it, see TriangleCollider. Triangles within the margin also give one. The pose and what it gives
// are in the surface's space
void AddSurfaceContacts( const Collider& solid, const RigidTransform& solidPose, const Collider& surface, std::vector<ContactManifold>& outManifolds, float margin = 0.0f );
