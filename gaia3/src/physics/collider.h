#pragma once

#include <core/types.h>
#include <math/boundingBox.h>
#include <math/rigidTransform.h>
#include <physics/collisionFlags.h>
#include <physics/shapes/colliderShape.h>

class RigidBody;

// A shape in the PhysicsWorld that others touch. It moves with its body, and without one it stays where it is put
class Collider
{
public:
	virtual ~Collider() = default;

	const ColliderShape& GetShape() const { return m_Shape; }
	RigidBody*           GetBody() const { return m_Body; }

	// Note: Of its shape's center, in the world. Its body's when it has one
	RigidTransform GetPose() const;

	// Note: Call PhysicsWorld::UpdateCollider after changing one without a body
	void SetShape( const ColliderShape& shape ) { m_Shape = shape; }
	void SetPose( const RigidTransform& pose ) { m_Pose = pose; }
	void SetBody( RigidBody* body ) { m_Body = body; }

	const CollisionFlags& GetCollisionFlags() const { return m_CollisionFlags; }
	CollisionFlags&       GetCollisionFlags() { return m_CollisionFlags; }

	// Note: 0 slides like ice and 1 holds on a slope of up to 45 degrees, with another the same
	float GetFriction() const { return m_Friction; }
	void  SetFriction( float friction ) { m_Friction = friction; }

	// Note: The share of the speed of a hit it bounces back with. Of two colliders the bouncier counts
	float GetRestitution() const { return m_Restitution; }
	void  SetRestitution( float restitution ) { m_Restitution = restitution; }

protected:
	// Note: For each other one they detect, also when that one is removed. The PhysicsWorld calls them in the middle of a
	// step, so they can't change anything in it
	virtual void OnCollisionStarted( Collider& other ) {}
	virtual void OnCollisionEnded( Collider& other ) {}

	CollisionFlags m_CollisionFlags;
	float          m_Friction    = 0.5f;
	float          m_Restitution = 0.0f;

private:
	friend class PhysicsWorld;

	static constexpr u32 kNoHandle = ~0u;

	ColliderShape  m_Shape;
	RigidTransform m_Pose;
	RigidBody*     m_Body = nullptr;

	// Note: Set by the PhysicsWorld, its place there and its leaf in one of the trees, kNoHandle while out of it
	u32         m_Handle      = kNoHandle;
	u32         m_Leaf        = kNoHandle;
	bool        m_bMovingTree = false;
	BoundingBox m_Bounds;
};
