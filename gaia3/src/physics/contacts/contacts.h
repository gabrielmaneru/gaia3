#pragma once

#include <math/rigidTransform.h>
#include <math/shapes/capsule.h>
#include <math/shapes/orientedBox.h>
#include <math/shapes/sphere.h>
#include <physics/contacts/contactManifold.h>

#include <vector>

struct ColliderShape;

// Note: Where two shapes touch or overlap, false when they are apart. One inside the other goes out the nearest side
bool GetContact( const Sphere& first, const Sphere& second, ContactManifold& outManifold );
bool GetContact( const Sphere& first, const OrientedBox& second, ContactManifold& outManifold );
bool GetContact( const Sphere& first, const Capsule& second, ContactManifold& outManifold );
bool GetContact( const OrientedBox& first, const Sphere& second, ContactManifold& outManifold );
bool GetContact( const OrientedBox& first, const OrientedBox& second, ContactManifold& outManifold );
bool GetContact( const OrientedBox& first, const Capsule& second, ContactManifold& outManifold );
bool GetContact( const Capsule& first, const Sphere& second, ContactManifold& outManifold );
bool GetContact( const Capsule& first, const OrientedBox& second, ContactManifold& outManifold );
bool GetContact( const Capsule& first, const Capsule& second, ContactManifold& outManifold );

// Note: Any two shapes, centered where their poses put them, several manifolds for a mesh. Two meshes never touch
void AddContacts( const ColliderShape& first, const RigidTransform& firstPose, const ColliderShape& second, const RigidTransform& secondPose, std::vector<ContactManifold>& outManifolds );
