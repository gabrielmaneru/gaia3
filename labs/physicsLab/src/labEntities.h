#pragma once

#include "labScene.h"

#include <core/math/rigidTransform.h>
#include <core/physics/collider/collider.h>
#include <core/physics/rigidBody.h>

class Entity;

// Note: Each is an entity of the level, with a model asset and the collider that fits it. All have a PhysicsComponent

Entity& AddLabBox( const Vec3& size, const RigidTransform& pose, BodyType type = BodyType::Dynamic );
Entity& AddLabSphere( float radius, const RigidTransform& pose );
Entity& AddLabCylinder( float radius, float height, const RigidTransform& pose );

// Note: Four times its radius high, as stretching its model would deform the round ends
Entity& AddLabCapsule( float radius, const RigidTransform& pose );

// Note: A sphere, box, capsule or cylinder, a bit larger than size across
Entity& AddLabShape( ColliderType type, float size, const RigidTransform& pose );

// Note: A model with its .collider, size across its longest side
Entity& AddLabModel( const char* modelName, const char* colliderName, float size, const RigidTransform& pose );

// Note: A model that never moves, touched triangle by triangle
Entity& AddLabMesh( const char* modelName, float size, const RigidTransform& pose );

// Note: One of the labs' models made of simple shapes, with the .collider of the same name
Entity& AddLabCompound( const char* name, const RigidTransform& pose );

// Note: The labs' humanoid, with the bodies and joints of its .collider. Standing, with pose between its feet
Entity& AddLabRagdoll( const RigidTransform& pose );

// Note: Its collider's lines in wireframe, its model otherwise. Without a model it is always lines, and a mesh is only its model.
// One that is touched is orange
void DrawLabEntity( Entity& entity, bool bWireframe, bool bTouched = false );
