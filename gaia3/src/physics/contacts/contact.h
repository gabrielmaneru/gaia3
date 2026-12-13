#pragma once

#include <math/vector.h>
#include <physics/contacts/contactManifold.h>

class Collider;

// What the solver pushed with at a contact point in a step, the same on both bodies in opposite directions
struct ContactImpulse
{
	float normal = 0.0f;

	// Note: On the second body, along the surface
	Vec3 friction = Vec3::V_Zero;
};

// Two colliders touching. One and a mesh have a contact for each direction they touch from
struct Contact
{
	Collider*       first  = nullptr;
	Collider*       second = nullptr;
	ContactManifold manifold;

	// Note: One for each of the manifold's points
	ContactImpulse impulses[ContactManifold::kMaxPoints];
};
