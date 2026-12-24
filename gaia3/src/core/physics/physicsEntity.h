#pragma once

#include <core/math/rigidTransform.h>
#include <core/system/types.h>

class PhysicsActor;

// What the physics knows about an entity. In a level it is always an Entity. The collision functions are called in the middle of a step,
// so they can't create or destroy anything in the world
class PhysicsEntity
{
public:
	virtual ~PhysicsEntity() = default;

	// Note: Where to draw the entity, called at most once a frame, after all the steps. The actor is already there
	virtual void SetPoseFromPhysics( const RigidTransform& pose ) = 0;

	// Note: Called when it starts and stops touching an actor that it detects, also when that actor is destroyed. Actors that push each other
	// aren't told
	virtual void OnCollisionStarted( PhysicsActor& other ) = 0;
	virtual void OnCollisionEnded( PhysicsActor& other )   = 0;
};
