#pragma once

#include <core/types.h>
#include <math/rigidTransform.h>

class PhysicsActor;

// All that physics knows of an entity. Only an Entity is one in a level, where it is cast back to it. Some of it is
// told in the middle of a step, so it can't add or remove anything there
class PhysicsEntity
{
public:
	virtual ~PhysicsEntity() = default;

	// Note: Where to draw it, at most once a frame, after all its steps. It doesn't have to place the actor, which is already there
	virtual void SetPoseFromPhysics( const RigidTransform& pose ) = 0;

	// Note: When one of its bodies starts and stops touching one of another actor that it detects, also when that one is removed. Those
	// that are pushed apart tell nothing
	virtual void OnCollisionStarted( u32 body, PhysicsActor& other, u32 otherBody ) = 0;
	virtual void OnCollisionEnded( u32 body, PhysicsActor& other, u32 otherBody )   = 0;
};
