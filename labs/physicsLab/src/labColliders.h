#pragma once

#include <gfx/color.h>
#include <math/geometry/raycast.h>
#include <math/scaledTransform.h>
#include <physics/colliderShape.h>
#include <physics/contacts/contactManifold.h>

#include <vector>

// Note: About a unit in size, stretched by the scale as a ColliderComponent's is
ColliderShape MakeLabCollider( ColliderType type, const Vec3& scale = Vec3::V_One );

// Note: A mesh draws nothing, its scene draws the model
void DrawLabCollider( const ColliderShape& shape, const RigidTransform& pose, const Color& color );
bool RaycastLabCollider( const ColliderShape& shape, const RigidTransform& pose, const Ray& ray, RayHit& outHit );

// Note: At each point, the overlap in red from one surface to the other, and an arrow along the normal
void DrawLabContacts( const ContactManifold& manifold );

// Note: Each manifold's normal, and the depth and feature of its points
void DrawLabContactsText( const std::vector<ContactManifold>& manifolds );

// Note: Sphere, box and capsule. True when it changed
bool EditLabColliderType( const char* label, ColliderType& type );
