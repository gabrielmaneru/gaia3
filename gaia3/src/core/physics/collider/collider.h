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

// Note: Levels save these numbers, so add new types before Triangle
enum class ColliderType : u8
{
	Sphere,
	Box,
	Capsule,
	Mesh,
	Compound,
	Cylinder,
	Hull,    // Only as a shape of a compound, or made from code
	Triangle // Only to find the contacts of a surface
};

// The size of a simple shape. Each type only uses the values it needs
struct ShapeSize
{
	// Note: The full size of a box
	Vec3 size = Vec3::V_One;

	float radius = 0.5f;

	// Note: The full height along Y, with the round ends of a capsule
	float height = 2.0f;
};

// A solid shape in the PhysicsWorld, with a class for each type. It doesn't know where it is, so everything it takes and gives is in
// its own space
class Collider
{
public:
	virtual ~Collider() = default;

	virtual ColliderType GetType() const = 0;

	// Note: The scale can't be negative. Round shapes stay round, with the largest scale across them. It does nothing to hulls, meshes and
	// compounds
	virtual void SetShapeSize( const ShapeSize& size, const Vec3& scale ) {}

	// Note: The farthest point along direction. Round shapes give a point of their middle, and their surface is GetRadius away from it
	virtual void  GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const = 0;
	virtual float GetRadius() const { return 0.0f; }

	// Note: Whether the farthest point slides along a curve instead of jumping between corners. GetRadius doesn't count
	virtual bool IsCurved() const { return false; }

	// Note: A surface isn't solid and never moves. Its contacts are found one triangle at a time
	virtual bool IsSurface() const { return false; }

	// Note: Only for surfaces. Adds the triangles that bounds may touch
	virtual void AddTriangles( const BoundingBox& bounds, std::vector<SurfaceTriangle>& outTriangles ) const {}

	// Note: Whether it touches nothing, like a hull without its file
	virtual bool IsEmpty() const { return false; }

	virtual BoundingBox GetBounds() const;

	// Note: Only for solid colliders
	virtual MassProperties GetMassProperties() const = 0;

	// Note: The center of mass
	virtual Vec3 GetCentroid() const { return Vec3::V_Zero; }

	// Note: A ray that starts inside hits at its origin. A mesh is hollow, and only its front is hit
	virtual bool Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const = 0;

	// Note: Where a shape is when the collider is at pose
	RigidTransform FindShapePose( const RigidTransform& pose, u32 index ) const;

	// Note: Only a compound has several shapes. GetShapePose is in the collider's space
	virtual u32                   GetShapeCount() const { return 1; }
	virtual const Collider&       GetShape( u32 index ) const { return *this; }
	virtual const RigidTransform& GetShapePose( u32 index ) const { return RigidTransform::V_Identity; }
	virtual void                  SetShapeFlags( u32 index, const CollisionFlags& flags ) { SetCollisionFlags( flags ); }

	const CollisionFlags& GetCollisionFlags() const { return m_CollisionFlags; }
	virtual void          SetCollisionFlags( const CollisionFlags& flags ) { m_CollisionFlags = flags; }

	// Note: Once an actor has the collider, change these three and the flags through the actor, so that sleeping bodies wake
	// Note: Two colliders with 0 slide like on ice, and with 1 they hold on slopes of up to 45 degrees
	float GetFriction() const { return m_Friction; }
	void  SetFriction( float friction ) { m_Friction = friction; }

	// Note: The part of a hit's speed that bounces back. The larger of the two colliders counts
	float GetRestitution() const { return m_Restitution; }
	void  SetRestitution( float restitution ) { m_Restitution = restitution; }

	// Note: How hard it is to roll or to spin in place, in meters. It is how far ahead of its middle a real wheel presses the ground.
	// The larger of the two colliders counts
	float GetRollingFriction() const { return m_RollingFriction; }
	void  SetRollingFriction( float friction ) { m_RollingFriction = friction; }

	// Note: Draws every shape in the same color, with the collider at pose. Solid draws its triangles instead of its lines
	virtual void Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid = false ) const {}

protected:
	// Note: A shape without size would have no inertia
	static constexpr float kMinSize = 0.001f;

private:
	CollisionFlags m_CollisionFlags;
	float          m_Friction        = 0.5f;
	float          m_Restitution     = 0.0f;
	float          m_RollingFriction = 0.01f;
};

// Note: The same as the collider's functions, for a collider at pose. Everything is in the space of the pose
void GetTransformedSupportPoint( const Collider& collider, const RigidTransform& pose, const Vec3& direction, SupportPointInfo& outSupport );

// Note: Made from the farthest points, so it is tighter than turning GetBounds, but slower
BoundingBox GetTransformedBounds( const Collider& collider, const RigidTransform& pose );

bool RaycastTransformed( const Collider& collider, const RigidTransform& pose, const Ray& ray, float maxDistance, RayHit& outHit );
