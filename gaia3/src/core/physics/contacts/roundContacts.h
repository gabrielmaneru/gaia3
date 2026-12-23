#pragma once

#include <core/math/shapes/capsule.h>
#include <core/math/shapes/cylinder.h>
#include <core/math/shapes/sphere.h>
#include <core/physics/contacts/contactManifold.h>

// Note: Where two round shapes touch, from the closest points of their middles, as they touch when those are nearer than their
// radii. A sphere is also a capsule whose ends meet. False when they are farther apart than the margin
bool GetContact_SphereSphere( const Sphere& first, const Sphere& second, ContactManifold& outManifold, float margin = 0.0f );
bool GetContact_CapsuleCapsule( const Capsule& first, const Capsule& second, ContactManifold& outManifold, float margin = 0.0f );

// Note: From the cylinder's closest point to the sphere's center, or out of its nearest side when the center is inside
bool GetContact_CylinderSphere( const Cylinder& cylinder, const Sphere& sphere, ContactManifold& outManifold, float margin = 0.0f );
