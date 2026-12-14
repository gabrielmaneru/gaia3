#pragma once

#include <math/shapes/capsule.h>
#include <math/shapes/orientedBox.h>
#include <math/shapes/sphere.h>
#include <math/shapes/triangle.h>
#include <physics/contacts/contactManifold.h>

// Note: Where a round shape touches another, from the closest points of their middles, as they touch when those are nearer than
// their radii. A sphere is also a capsule whose ends meet. False when they are apart

bool GetContact_SphereSphere( const Sphere& first, const Sphere& second, ContactManifold& outManifold );
bool GetContact_CapsuleCapsule( const Capsule& first, const Capsule& second, ContactManifold& outManifold );
bool GetContact_CapsuleBox( const Capsule& first, const OrientedBox& second, ContactManifold& outManifold );

// Note: A capsule through the triangle always goes out its front
bool GetContact_CapsuleTriangle( const Capsule& first, const Triangle& second, ContactManifold& outManifold );
