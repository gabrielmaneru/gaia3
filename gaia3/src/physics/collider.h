#pragma once

#include <core/types.h>
#include <math/boundingBox.h>
#include <math/rigidTransform.h>
#include <physics/colliderShape.h>

class RigidBody;

// A shape in the PhysicsWorld that others touch. It moves with its body, and without one it stays where it is put
class Collider
{
public:
	static constexpr u32 kFlagCount = 32;
	static constexpr u32 kAllFlags  = ~0u;

	virtual ~Collider() = default;

	const ColliderShape& GetShape() const { return m_Shape; }
	RigidBody*           GetBody() const { return m_Body; }

	// Note: Of its shape's center, in the world. Its body's when it has one
	RigidTransform GetPose() const;

	// Note: Call PhysicsWorld::UpdateCollider after changing one without a body
	void SetShape( const ColliderShape& shape ) { m_Shape = shape; }
	void SetPose( const RigidTransform& pose ) { m_Pose = pose; }
	void SetBody( RigidBody* body ) { m_Body = body; }

	// Note: What it is, and what it touches. Two colliders touch when each one includes a type of the other
	u32  GetTypeFlags() const { return m_TypeFlags; }
	u32  GetIncludeFlags() const { return m_IncludeFlags; }
	void SetTypeFlags( u32 flags ) { m_TypeFlags = flags; }
	void SetIncludeFlags( u32 flags ) { m_IncludeFlags = flags; }
	bool CanTouch( const Collider& other ) const;

	// Note: 0 slides like ice and 1 holds on a slope of up to 45 degrees, with another the same
	float GetFriction() const { return m_Friction; }
	void  SetFriction( float friction ) { m_Friction = friction; }

	// Note: The share of the speed of a hit it bounces back with. Of two colliders the bouncier counts
	float GetRestitution() const { return m_Restitution; }
	void  SetRestitution( float restitution ) { m_Restitution = restitution; }

protected:
	u32   m_TypeFlags    = 1;
	u32   m_IncludeFlags = kAllFlags;
	float m_Friction     = 0.5f;
	float m_Restitution  = 0.0f;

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
