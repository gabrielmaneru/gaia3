#pragma once

#include <gfx/color.h>
#include <math/rigidTransform.h>

class Bvh;
class Collider;
class EditorDebugDraw;
class PhysicsWorld;
struct ContactManifold;

// What DrawPhysicsWorld shows
struct PhysicsDrawSettings
{
	bool bColliders = false;
	bool bContacts  = false;
	bool bTrees     = false;
};

void DrawPhysicsWorld( EditorDebugDraw& draw, const PhysicsWorld& world, const PhysicsDrawSettings& settings );

// Note: Over everything, where its entity is drawn, as its body can be a step ahead. Static in blue, kinematic in pink,
// dynamic in green, and orange when it resolves nothing. Each piece of a compound by its own flags
void DrawCollider( EditorDebugDraw& draw, const Collider& collider );

// Note: With its center at another pose. A mesh with too many triangles to draw every frame is only its box
void DrawCollider( EditorDebugDraw& draw, const Collider& collider, const RigidTransform& pose, const Color& color, bool bDepthTest = true );

// Note: At each point, the overlap in red from one surface to the other, and an arrow along the normal. Fainter where they are
// still apart
void DrawContacts( EditorDebugDraw& draw, const ContactManifold& manifold );

// Note: The box of every node, fainter for those that aren't a leaf
void DrawTree( EditorDebugDraw& draw, const Bvh& tree, const Color& color );
