#pragma once

#include "labModels.h"

#include <core/physics/collider/hullCollider.h>
#include <core/physics/contacts/contactManifold.h>
#include <core/utils/color.h>

#include <vector>

// Note: About one unit in size, and scaled like the collider of a PhysicsComponent
unique<Collider> MakeLabCollider( ColliderType type, const Vec3& scale = Vec3::V_One );

// Note: From the .collider of the model, about as large as the others. Its center of mass is at the origin, and it is turned to the axes of
// its inertia
unique<HullCollider> MakeLabHull( LabModel model, const Vec3& scale = Vec3::V_One );

// Note: Its lines and a see-through fill. Draws nothing for a mesh, as its scene draws the model
void DrawLabCollider( const Collider& collider, const RigidTransform& pose, const Color& color );
bool RaycastLabCollider( const Collider& collider, const RigidTransform& pose, const Ray& ray, RayHit& outHit );

// Note: Shows the normal of each manifold, and the depth and features of its points
void DrawLabContactsText( const std::vector<ContactManifold>& manifolds );

// Note: The types are sphere, box, capsule and cylinder. Returns true when it changed
bool EditLabColliderType( const char* label, ColliderType& type );
