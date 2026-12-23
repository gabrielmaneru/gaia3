#pragma once

#include <core/math/matrix.h>
#include <core/math/mathDefines.h>
#include <core/math/rigidTransform.h>
#include <core/math/shapes/convexHull.h>
#include <core/math/shapes/plane.h>
#include <core/math/vector.h>
#include <core/physics/collider/collider.h>
#include <core/physics/collisionFlags.h>
#include <core/physics/joints/joint.h>
#include <core/system/types.h>

#include <float.h>

#include <optional>
#include <string>
#include <vector>

// A flat end of a collider, across one of its axes
struct ColliderCut
{
	static constexpr u32 kSideCount = 6;

	// Note: +X, -X, +Y, -Y, +Z, -Z
	u32 side = 3;

	// Note: How deep it goes from that side, as a share of the way to the other one
	float depth = 0.0f;
};

// What the Model Editor makes a hull with, kept to go on from there
struct ColliderSettings
{
	u32 maxCorners = 32;

	// Note: 0 is inside the model and 1 around all of it
	float fit = 0.5f;

	// Note: Corners that stay when it is made again
	std::vector<Vec3>        pinned;
	std::vector<ColliderCut> cuts;

	// Note: By name, empty for the whole model
	std::vector<std::string> meshes;

	// Note: Where it was cut from other shapes. It stays behind all of them
	std::vector<Plane> planes;
};

// One convex solid of a body, in the model's space. A hull, a sphere, a box, a capsule or a cylinder
struct ColliderShape
{
	ColliderType type = ColliderType::Hull;

	// Note: Only of a hull
	ConvexHull hull;

	// Note: Only of the others. They stand along Y, and a capsule's height is the whole one, round ends included
	RigidTransform pose;
	Vec3           size   = Vec3::V_One;
	float          radius = 0.5f;
	float          height = 2.0f;

	// Note: How heavy it is for its size next to the other shapes, 0 for one that is only there to be touched
	float density = 1.0f;

	// Note: Without them it takes the PhysicsComponent's
	std::optional<CollisionFlags> flags;

	// Note: What the hull was made with. Transform leaves it as it is, the Model Editor moves it itself
	ColliderSettings Editor_settings;

	void Transform( const Matrix44& matrix );
};

// What moves as one solid, with all its shapes. The bone it moves is known by its index
struct ColliderBody
{
	static constexpr u32 kNoBone = ~0u;

	std::vector<ColliderShape> shapes;
	u32                        bone = kNoBone;

	// Note: Only for the Model Editor. It finds the bone again by its label when a model comes back with them in another order
	std::string Editor_label;
	std::string Editor_boneLabel;
};

// How two bodies hold each other, known by their index. See the class of each type for what its values are
struct ColliderJoint
{
	JointType type   = JointType::Ball;
	u32       first  = 0;
	u32       second = 1;

	// Note: In the model's space as it is at rest. A ball's axis is its Y and a hinge's its X, and a spring starts there
	RigidTransform place;

	// Note: In radians. The range is a ball's twist or a hinge's angle
	float cone    = kPi;
	float lowest  = -kPi;
	float highest = kPi;

	// Note: Where the middle of a ball's cone is from how the model is at rest
	Quat middle;

	float friction       = 0.0f;
	bool  bBodiesCollide = false;

	// Note: Of a hinge
	float motorSpeed  = 0.0f;
	float motorTorque = 0.0f;

	// Note: Of a spring, where it ends in the model's space
	Vec3  end;
	float length    = 0.0f;
	float frequency = 1.0f;
	float damping   = 0.2f;
	float shortest  = 0.0f;
	float longest   = FLT_MAX;

	void Editor_Transform( const Matrix44& matrix );
};

// What a .collider has. The first body is the main one, that goes with the entity
struct ColliderData
{
	std::vector<ColliderBody>  bodies;
	std::vector<ColliderJoint> joints;

	bool IsEmpty() const { return bodies.empty(); }

	// Note: Of every body, in order
	std::vector<const ColliderShape*> GetShapes() const;
};

// Note: Without a size, mesh or shapes yet
unique<Collider> MakeCollider( ColliderType type );

// Note: The pose is where to put it in a compound
unique<Collider> MakeCollider( const ColliderShape& shape, const Vec3& scale, RigidTransform& outPose );

// Note: A compound with the shapes of every body, in order, and the number of the body that each one is on
unique<Collider> MakeCollider( const ColliderData& data, const Vec3& scale, std::vector<u32>& outBodies );

// Note: Model is where the model is in the space of the first body's actor, with both bodies in their place for it
unique<Joint> MakeJoint( const ColliderJoint& joint, PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& model );
