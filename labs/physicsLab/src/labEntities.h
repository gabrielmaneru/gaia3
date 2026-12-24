#pragma once

#include "labScene.h"

#include <core/math/rigidTransform.h>
#include <core/physics/collider/collider.h>
#include <core/physics/rigidBody.h>

class Entity;

// Note: Each function makes an entity in the level, with a model and a PhysicsComponent with the collider that fits it

Entity& AddLabBox( const Vec3& size, const RigidTransform& pose, BodyType type = BodyType::Dynamic );
Entity& AddLabSphere( float radius, const RigidTransform& pose );
Entity& AddLabCylinder( float radius, float height, const RigidTransform& pose );

// Note: The height is four times the radius, as another height would deform the round ends of the model
Entity& AddLabCapsule( float radius, const RigidTransform& pose );

// Note: A sphere, box, capsule or cylinder, a bit larger than size
Entity& AddLabShape( ColliderType type, float size, const RigidTransform& pose );

// Note: A model with its .collider. size is its longest side
Entity& AddLabModel( const char* modelName, const char* colliderName, float size, const RigidTransform& pose );

// Note: A model that never moves and collides with its triangles
Entity& AddLabMesh( const char* modelName, float size, const RigidTransform& pose );

// Note: One of the labs' models made of simple shapes, with the .collider that has the same name
Entity& AddLabCompound( const char* name, const RigidTransform& pose );

// Note: The engine's humanoid, with the bodies and joints of its .collider. It is standing, and pose is the point between its feet
Entity& AddLabRagdoll( const RigidTransform& pose );

// Note: The color of what a scene marks. None is the usual one
enum class LabTint : u8
{
	None,
	Orange,
	Red,
	Green
};

// Note: Shows its model, or draws the lines of its collider. Without a model it always draws the lines, and a mesh is always shown as its model.
void DrawLabEntity( Entity& entity, LabLook look, LabTint tint = LabTint::None );
