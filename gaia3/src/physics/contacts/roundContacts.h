#pragma once

#include <math/shapes/capsule.h>
#include <math/shapes/orientedBox.h>
#include <math/shapes/sphere.h>
#include <math/shapes/triangle.h>
#include <physics/contacts/contactManifold.h>

// Note: Round shapes touch when their middles are nearer than their radii, so these work from the closest points. A
// sphere is also a capsule whose ends meet
bool GetRoundContact( const Sphere& first, const Sphere& second, ContactManifold& outManifold );
bool GetRoundContact( const Capsule& first, const Capsule& second, ContactManifold& outManifold );
bool GetRoundContact( const Capsule& first, const OrientedBox& second, ContactManifold& outManifold );

// Note: A capsule through the triangle always goes out its front
bool GetRoundContact( const Capsule& first, const Triangle& second, ContactManifold& outManifold );
