#pragma once

#include <gfx/color.h>
#include <math/rigidTransform.h>

class Bvh;
class Collider;
class EditorDebugDraw;
class Joint;
class PhysicsActor;
class PhysicsWorld;
struct ContactManifold;

// What DrawPhysicsWorld shows
struct PhysicsDrawSettings
{
	bool bColliders = false;
	bool bContacts  = false;
	bool bIslands   = false;
	bool bJoints    = false;
	bool bTrees     = false;
};

void DrawPhysicsWorld( EditorDebugDraw& draw, const PhysicsWorld& world, const PhysicsDrawSettings& settings );

// Note: The one of an actor, over everything and where its entity is drawn, as the body can be a step ahead. Static in blue, kinematic
// in pink, dynamic in green, darker while asleep, and orange when it resolves nothing. Each shape of a compound by its own flags
void DrawCollider( EditorDebugDraw& draw, const PhysicsActor& actor );

// Note: The same, all of it in one color
void DrawCollider( EditorDebugDraw& draw, const PhysicsActor& actor, const Color& color, bool bDepthTest = true );

// Note: One at a pose. A mesh with too many triangles to draw every frame is only its box
void DrawCollider( EditorDebugDraw& draw, const Collider& collider, const RigidTransform& pose, const Color& color, bool bDepthTest = true );

// Note: At each point, the overlap in red from one surface to the other, and an arrow along the normal. Fainter where they are
// still apart
void DrawContacts( EditorDebugDraw& draw, const ContactManifold& manifold );

// Note: Over everything, where its bodies are drawn. From the center of each to its point, and in orange what is between both points.
// A ball's cone in cyan with the second's axis in yellow, and its range of twists in pink with where it is in yellow. A hinge's
// range the same, and its axis in cyan. A spring in cyan too, with as many turns however long it is
void DrawJoint( EditorDebugDraw& draw, const Joint& joint );

// Note: A box around each island, gray for those asleep and yellow for the others
void DrawIslands( EditorDebugDraw& draw, const PhysicsWorld& world );

// Note: The box of every node, fainter for those that aren't a leaf
void DrawTree( EditorDebugDraw& draw, const Bvh& tree, const Color& color );
