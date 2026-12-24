#pragma once

#include <core/math/shapes/capsule.h>
#include <core/math/shapes/cylinder.h>
#include <core/math/shapes/sphere.h>
#include <core/physics/contacts/contactManifold.h>

// Note: Where two round shapes touch, from the closest points of their middles. A sphere also works as a capsule without length. Returns
// false when they are farther apart than the margin
bool GetContact_SphereSphere( const Sphere& first, const Sphere& second, ContactManifold& outManifold, float margin = 0.0f );
bool GetContact_CapsuleCapsule( const Capsule& first, const Capsule& second, ContactManifold& outManifold, float margin = 0.0f );

// Note: Uses the closest point of the cylinder to the sphere's center. When the center is inside, it goes out of the nearest side
bool GetContact_CylinderSphere( const Cylinder& cylinder, const Sphere& sphere, ContactManifold& outManifold, float margin = 0.0f );
