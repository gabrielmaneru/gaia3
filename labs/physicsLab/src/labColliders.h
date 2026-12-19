#pragma once

#include "labModels.h"

#include <gfx/color.h>
#include <physics/collider/hullCollider.h>
#include <physics/contacts/contactManifold.h>

#include <vector>

// Note: About a unit in size, stretched by the scale as a ColliderComponent's is
unique<Collider> MakeLabCollider( ColliderType type, const Vec3& scale = Vec3::V_One );

// Note: From the model's .collider, about as big as the others, around its center of mass. It is along the axes of its inertia, which
// are turned from the model's
unique<HullCollider> MakeLabHull( LabModel model, const Vec3& scale = Vec3::V_One );

// Note: A compound of that hull, as a ColliderComponent makes with the same .collider. In several shapes it is closer to the model, also
// cut in the Model Editor. The dragon only has the hull
unique<Collider> MakeLabCompound( LabModel model, const Vec3& scale = Vec3::V_One, bool bInShapes = false );

// Note: A mesh draws nothing, its scene draws the model
void DrawLabCollider( const Collider& collider, const Color& color );
bool RaycastLabCollider( const Collider& collider, const Ray& ray, RayHit& outHit );

// Note: See DrawContacts in editor/physicsDraw.h
void DrawLabContacts( const ContactManifold& manifold );

// Note: Each manifold's normal, and the depth and features of its points
void DrawLabContactsText( const std::vector<ContactManifold>& manifolds );

// Note: Sphere, box, capsule and cylinder. True when it changed
bool EditLabColliderType( const char* label, ColliderType& type );
