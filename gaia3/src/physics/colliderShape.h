#pragma once

#include <core/types.h>
#include <math/boundingBox.h>
#include <math/rigidTransform.h>
#include <math/shapes/capsule.h>
#include <math/shapes/orientedBox.h>
#include <math/shapes/sphere.h>
#include <math/vector.h>

class CollisionHull;
class CollisionMesh;

enum class ColliderType : u8
{
	Sphere,
	Box,
	Capsule,
	Mesh,
	Hull
};

// A collider's shape in its entity's space. Each type only uses its own sizes
struct ColliderShape
{
	ColliderType type   = ColliderType::Box;
	Vec3         center = Vec3::V_Zero;

	// Note: Of a hull, whose axes of inertia can be turned from the entity's
	Quat rotation = Quat::V_Identity;

	// Note: Of a box, or the one around a mesh
	Vec3 halfSize = Vec3( 0.5f, 0.5f, 0.5f );

	// Note: Of a sphere or a capsule
	float radius = 0.5f;

	// Note: Of a capsule, which stands along Y, from its center to the middle of each round end
	float halfHeight = 0.5f;

	// Note: Of a mesh, which touches nothing without it
	shared<const CollisionMesh> mesh;

	// Note: Of a hull, around the center and along the rotation
	shared<const CollisionHull> hull;

	// Note: From the entity, without its scale
	RigidTransform GetLocalPose() const { return RigidTransform( center, rotation ); }

	// Note: With its center at the pose. Only for a shape of that type
	Sphere      GetSphere( const RigidTransform& pose ) const;
	OrientedBox GetBox( const RigidTransform& pose ) const;
	Capsule     GetCapsule( const RigidTransform& pose ) const;

	// Note: How hard it is to turn around each axis through its center, for a solid shape of the mass. A mesh turns like its box,
	// and a hull like a sphere one unit across without its pieces
	Vec3 GetInertia( float mass ) const;

	// Note: The box along the world's axes around it, with its center at the pose
	BoundingBox GetBounds( const RigidTransform& pose ) const;
};
