#pragma once

#include <core/math/boundingBox.h>
#include <core/math/geometry/raycast.h>
#include <core/math/rigidTransform.h>
#include <core/math/shapes/ray.h>
#include <core/math/vector.h>
#include <core/physics/collisionFlags.h>
#include <core/physics/massProperties.h>
#include <core/physics/shapes/supportPointInfo.h>
#include <core/physics/shapes/surfaceTriangle.h>
#include <core/system/types.h>

#include <vector>

struct Color;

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

// How big a simple shape is. Each one only takes what it has
struct ShapeSize
{
	// Note: The whole box
	Vec3 size = Vec3::V_One;

	float radius = 0.5f;

	// Note: The whole one along Y, round ends included
	float height = 2.0f;
};

// Something solid in the PhysicsWorld that others touch, with a class for each shape. It doesn't know where it is, so
// all it takes and gives is in its own space
class Collider
{
public:
	virtual ~Collider() = default;

	virtual ColliderType GetType() const = 0;

	// Note: The scale can't be negative. What is round stays round, growing with the largest one across. It does nothing to a shape made of
	// something else, like a hull
	virtual void SetShapeSize( const ShapeSize& size, const Vec3& scale ) {}

	// Note: Its farthest point along direction. A round one gives its middle's, with its surface at GetRadius from there
	virtual void  GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const = 0;
	virtual float GetRadius() const { return 0.0f; }

	// Note: Without counting what GetRadius puts around it. Its farthest point moves with the direction instead of staying on a corner
	virtual bool IsCurved() const { return false; }

	// Note: A surface isn't solid and can have any shape, so its contacts are found triangle by triangle. It never moves
	virtual bool IsSurface() const { return false; }

	// Note: Only a surface has them. The ones that bounds may touch, by their number
	virtual void AddTriangles( const BoundingBox& bounds, std::vector<SurfaceTriangle>& outTriangles ) const {}

	// Note: Touches nothing, like one without its file
	virtual bool IsEmpty() const { return false; }

	virtual BoundingBox GetBounds() const;

	// Note: Of a solid one
	virtual MassProperties GetMassProperties() const = 0;

	// Note: Its center of mass
	virtual Vec3 GetCentroid() const { return Vec3::V_Zero; }

	// Note: One that starts inside hits at its origin, unless it is a mesh, which is hollow and only has a front
	virtual bool Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const = 0;

	// Note: Where one of its shapes is when it is at pose
	RigidTransform FindShapePose( const RigidTransform& pose, u32 index ) const;

	// Note: Only a compound has others, the rest are their only shape. The pose is from this one's
	virtual u32                   GetShapeCount() const { return 1; }
	virtual const Collider&       GetShape( u32 index ) const { return *this; }
	virtual const RigidTransform& GetShapePose( u32 index ) const { return RigidTransform::V_Identity; }
	virtual void                  SetShapeFlags( u32 index, const CollisionFlags& flags ) { SetCollisionFlags( flags ); }

	const CollisionFlags& GetCollisionFlags() const { return m_CollisionFlags; }
	virtual void          SetCollisionFlags( const CollisionFlags& flags ) { m_CollisionFlags = flags; }

	// Note: Once an actor has it, change these three and the flags through the actor, for bodies asleep to notice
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

	// Note: Where pose is, a compound with all its shapes in the same color
	virtual void Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest ) const {}

protected:
	// Note: One of no size has no inertia
	static constexpr float kMinSize = 0.001f;

private:
	CollisionFlags m_CollisionFlags;
	float          m_Friction        = 0.5f;
	float          m_Restitution     = 0.0f;
	float          m_RollingFriction = 0.01f;
};

// Note: The same as its functions for one that is at pose, with everything in the space the pose is in
void GetTransformedSupportPoint( const Collider& collider, const RigidTransform& pose, const Vec3& direction, SupportPointInfo& outSupport );

// Note: By its farthest points, so tighter than turning GetBounds, and slower
BoundingBox GetTransformedBounds( const Collider& collider, const RigidTransform& pose );

bool RaycastTransformed( const Collider& collider, const RigidTransform& pose, const Ray& ray, float maxDistance, RayHit& outHit );
