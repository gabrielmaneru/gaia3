#pragma once

#include <core/types.h>
#include <math/boundingBox.h>
#include <math/geometry/raycast.h>
#include <math/rigidTransform.h>
#include <math/shapes/ray.h>
#include <math/vector.h>
#include <physics/collisionFlags.h>
#include <physics/massProperties.h>
#include <physics/shapes/supportPointInfo.h>
#include <physics/shapes/surfaceTriangle.h>

#include <vector>

class Collider;
class RigidBody;

// Note: Levels save its number, so a new one goes before Triangle
enum class ColliderType : u8
{
	Sphere,
	Box,
	Capsule,
	Mesh,
	Compound,
	Cylinder,
	Hull,    // Only a shape, or made by code
	Triangle // Only for the contacts of a surface
};

// Told when one of its colliders starts and stops touching each other one they detect, also when that one is removed. The
// PhysicsWorld calls it in the middle of a step, so it can't change anything in it
class ColliderListener
{
public:
	virtual ~ColliderListener() = default;

	virtual void OnCollisionStarted( Collider& collider, Collider& other ) = 0;
	virtual void OnCollisionEnded( Collider& collider, Collider& other )   = 0;
};

// Something solid in the PhysicsWorld that others touch, with a class for each shape. It moves with its body, and without one it stays where it is put
class Collider
{
public:
	virtual ~Collider() = default;

	virtual ColliderType GetType() const = 0;

	// Note: Its farthest point along direction, in the world. A round one gives its middle's, with its surface at GetRadius from there
	virtual void  GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const = 0;
	virtual float GetRadius() const { return 0.0f; }

	// Note: Without counting what GetRadius puts around it. Its farthest point moves with the direction instead of staying on a corner
	virtual bool IsCurved() const { return false; }

	// Note: A surface isn't solid and can have any shape, so its contacts are found triangle by triangle. It never moves
	virtual bool IsSurface() const { return false; }

	// Note: Only a surface has them. The ones that bounds may touch, all in the world, by their number
	virtual void AddTriangles( const BoundingBox& bounds, std::vector<SurfaceTriangle>& outTriangles ) const {}

	// Note: Touches nothing, like one without its file
	virtual bool IsEmpty() const { return false; }

	// Note: The box along the world's axes around it
	virtual BoundingBox GetBounds() const;

	// Note: Of a solid one, in the space of its pose
	virtual MassProperties GetMassProperties() const = 0;

	// Note: Its center of mass, in the world
	virtual Vec3 GetCentroid() const { return GetPose().position; }

	// Note: One that starts inside hits at its origin, unless it is a mesh, which is hollow and only has a front
	virtual bool Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const = 0;

	// Note: In the world. Its body's, or the one it was given without one
	RigidTransform GetPose() const;
	RigidBody*     GetBody() const { return m_Body; }

	// Note: Call PhysicsWorld::UpdateCollider after changing the pose or the size of one without a body
	void SetPose( const RigidTransform& pose ) { m_Pose = pose; }

	// Note: Only a compound has others, the rest are their only shape
	virtual u32             GetShapeCount() const { return 1; }
	virtual const Collider& GetShape( u32 index ) const { return *this; }
	virtual BoundingBox     GetShapeBounds( u32 index ) const { return GetBounds(); }

	// Note: Puts the shapes of a compound where it is now, as PhysicsWorld::UpdateCollider does
	virtual void PlaceShapes() {}

	void SetBody( RigidBody* body ) { m_Body = body; }

	// Note: Null when nothing has to be told
	ColliderListener* GetListener() const { return m_Listener; }
	void              SetListener( ColliderListener* listener ) { m_Listener = listener; }

	const CollisionFlags& GetCollisionFlags() const { return m_CollisionFlags; }
	virtual void          SetCollisionFlags( const CollisionFlags& flags ) { m_CollisionFlags = flags; }

	// Note: Call PhysicsWorld::WakeAround after changing any of these three, or the flags, for bodies asleep to notice
	// Note: 0 slides like ice and 1 holds on a slope of up to 45 degrees, with another the same
	float GetFriction() const { return m_Friction; }
	void  SetFriction( float friction ) { m_Friction = friction; }

	// Note: The share of the speed of a hit it bounces back with. Of two colliders the bouncier counts
	float GetRestitution() const { return m_Restitution; }
	void  SetRestitution( float restitution ) { m_Restitution = restitution; }

	// Note: How hard it is to roll or to spin in place, in meters, as how far ahead of its middle a real wheel presses the ground.
	// Of two colliders the largest counts
	float GetRollingFriction() const { return m_RollingFriction; }
	void  SetRollingFriction( float friction ) { m_RollingFriction = friction; }

	// Note: How far it can move in the step the PhysicsWorld takes, so a contact is found before it gets there
	float GetReach() const { return m_Reach; }

private:
	friend class CompoundCollider;
	friend class PhysicsWorld;

	static constexpr u32 kNoHandle = ~0u;

	RigidTransform    m_Pose;
	RigidBody*        m_Body     = nullptr;
	ColliderListener* m_Listener = nullptr;

	CollisionFlags m_CollisionFlags;
	float          m_Friction        = 0.5f;
	float          m_Restitution     = 0.0f;
	float          m_RollingFriction = 0.01f;

	// Note: Set by the PhysicsWorld, its place there and its leaf in one of the trees, kNoHandle while out of it
	u32         m_Handle      = kNoHandle;
	u32         m_Leaf        = kNoHandle;
	bool        m_bMovingTree = false;
	BoundingBox m_Bounds;
	float       m_Reach = 0.0f;
};
