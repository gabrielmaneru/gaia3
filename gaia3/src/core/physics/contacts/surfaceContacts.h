#pragma once

#include <core/physics/contacts/contactManifold.h>

#include <vector>

class Collider;
struct RigidTransform;

// Note: Adds one manifold for each direction in which a solid touches a surface, all in the surface's space. A solid whose center is behind
// a triangle doesn't touch it. Edges inside a flat surface act as part of it, so nothing catches on them. The second feature of each
// point says which triangle made it, see TriangleCollider. Triangles closer than the margin also count
void AddSurfaceContacts( const Collider& solid, const RigidTransform& solidPose, const Collider& surface, std::vector<ContactManifold>& outManifolds, float margin = 0.0f );
