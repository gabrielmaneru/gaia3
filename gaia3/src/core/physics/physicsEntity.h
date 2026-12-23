#pragma once

#include <core/math/rigidTransform.h>
#include <core/system/types.h>

class PhysicsActor;

// All that physics knows of an entity. Only an Entity is one in a level, where it is cast back to it. Some of it is
// told in the middle of a step, so it can't add or remove anything there
class PhysicsEntity
{
public:
	virtual ~PhysicsEntity() = default;

	// Note: Where to draw it, at most once a frame, after all its steps. It doesn't have to move the actor, which is already there
	virtual void SetPoseFromPhysics( const RigidTransform& pose ) = 0;

	// Note: When it starts and stops touching another one that it detects, also when that one is removed. Those that are pushed apart
	// tell nothing
	virtual void OnCollisionStarted( PhysicsActor& other ) = 0;
	virtual void OnCollisionEnded( PhysicsActor& other )   = 0;
};
