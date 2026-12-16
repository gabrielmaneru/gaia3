#pragma once

#include <math/shapes/capsule.h>
#include <math/shapes/sphere.h>
#include <physics/contacts/contactManifold.h>

// Note: Where two round shapes touch, from the closest points of their middles, as they touch when those are nearer than their
// radii. A sphere is also a capsule whose ends meet. False when they are apart
bool GetContact_SphereSphere( const Sphere& first, const Sphere& second, ContactManifold& outManifold );
bool GetContact_CapsuleCapsule( const Capsule& first, const Capsule& second, ContactManifold& outManifold );
