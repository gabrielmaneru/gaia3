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

// A flat end of a hull, across one of its axes
struct ColliderCut
{
	static constexpr u32 kSideCount = 6;

	// Note: +X, -X, +Y, -Y, +Z, -Z
	u32 side = 3;

	// Note: How deep the cut goes from that side, from 0 to 1 of the hull's length
	float depth = 0.0f;
};

// The settings that the Model Editor made a hull with, so it can be made again
struct ColliderSettings
{
	u32 maxCorners = 32;

	// Note: 0 is inside the model and 1 around all of it
	float fit = 0.5f;

	// Note: Corners that stay when the hull is made again
	std::vector<Vec3>        pinned;
	std::vector<ColliderCut> cuts;

	// Note: The names of the meshes it is made from, empty for the whole model
	std::vector<std::string> meshes;

	// Note: Where it was cut apart from other shapes. The hull stays behind all these planes
	std::vector<Plane> planes;
};

// One convex shape of a body, in the model's space
struct ColliderShape
{
	ColliderType type = ColliderType::Hull;

	// Note: Only for a hull
	ConvexHull hull;

	// Note: For the other types. They stand along Y, and the height of a capsule counts its round ends
	RigidTransform pose;
	Vec3           size   = Vec3::V_One;
	float          radius = 0.5f;
	float          height = 2.0f;

	// Note: How heavy the shape is for its size, compared to the others. 0 is for a shape that only has to be touched
	float density = 1.0f;

	// Note: Without flags, the shape uses those of the PhysicsComponent
	std::optional<CollisionFlags> flags;

	// Note: Transform doesn't change the settings, the Model Editor moves them itself
	ColliderSettings Editor_settings;

	void Transform( const Matrix44& matrix );
};

// A part of the collider that moves as one solid. It can move a bone of the model, given by its index
struct ColliderBody
{
	static constexpr u32 kNoBone = ~0u;

	std::vector<ColliderShape> shapes;
	u32                        bone = kNoBone;

	// Note: Only for the Model Editor, which finds the bone by name when the model's bones change order
	std::string Editor_label;
	std::string Editor_boneLabel;
};

// A joint between two bodies, given by their index. BallJoint, HingeJoint and SpringJoint explain the values of each type
struct ColliderJoint
{
	JointType type   = JointType::Ball;
	u32       first  = 0;
	u32       second = 1;

	// Note: In the space of the model at rest. A ball's axis is Y and a hinge's is X. A spring starts here
	RigidTransform place;

	// Note: In radians. The range is the twist of a ball or the angle of a hinge
	float cone    = kPi;
	float lowest  = -kPi;
	float highest = kPi;

	// Note: Turns the middle of a ball's cone away from the model's rest pose
	Quat middle;

	float friction       = 0.0f;
	bool  bBodiesCollide = false;

	// Note: Only for a hinge
	float motorSpeed  = 0.0f;
	float motorTorque = 0.0f;

	// Note: Only for a spring. Where it ends, in the model's space
	Vec3  end;
	float length    = 0.0f;
	float frequency = 1.0f;
	float damping   = 0.2f;
	float shortest  = 0.0f;
	float longest   = FLT_MAX;

	void Editor_Transform( const Matrix44& matrix );
};

// The contents of a .collider. The entity goes with the first body
struct ColliderData
{
	std::vector<ColliderBody>  bodies;
	std::vector<ColliderJoint> joints;

	bool IsEmpty() const { return bodies.empty(); }

	// Note: The shapes of every body, in order
	std::vector<const ColliderShape*> GetShapes() const;
};

// Note: The collider still needs a size, a mesh or shapes
unique<Collider> MakeCollider( ColliderType type );

// Note: outPose is where the shape goes in a compound
unique<Collider> MakeCollider( const ColliderShape& shape, const Vec3& scale, RigidTransform& outPose );

// Note: Makes a compound with the shapes of every body, in order. outBodies has the body of each shape
unique<Collider> MakeCollider( const ColliderData& data, const Vec3& scale, std::vector<u32>& outBodies );

// Note: model is the model's pose in the space of the first body's actor. Both bodies have to be at rest
unique<Joint> MakeJoint( const ColliderJoint& joint, PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& model );
