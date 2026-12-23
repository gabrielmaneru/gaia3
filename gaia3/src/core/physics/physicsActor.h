#pragma once

#include <core/math/boundingBox.h>
#include <core/math/rigidTransform.h>
#include <core/model/skeleton.h>
#include <core/physics/collider/collider.h>
#include <core/physics/joints/joint.h>
#include <core/physics/massProperties.h>
#include <core/physics/rigidBody.h>
#include <core/system/types.h>

#include <utility>
#include <vector>

class PhysicsActor;
class PhysicsEntity;
class PhysicsWorld;
class SolverBody;

// What an actor holds as a part of it, like a pickup its cargo or a link of a chain the next one
struct ActorChild
{
	PhysicsActor* actor = nullptr;

	// Note: From a body of the parent to one of the child
	unique<Joint> joint;
};

struct BodyPair
{
	const RigidBody* first  = nullptr;
	const RigidBody* second = nullptr;
};

// One whole thing of a PhysicsWorld, that makes it and owns it. From outside it is a single collider, and inside it can have several
// bodies, each with some of its shapes, and the joints that hold them. The first body is always there, and always the same
class PhysicsActor
{
public:
	// Note: Null when it is nobody's
	PhysicsEntity* GetEntity() const { return m_Entity; }
	void           SetEntity( PhysicsEntity* entity ) { m_Entity = entity; }

	// Note: Instead of the one it had, also to change its shape, or null for none. With the number of the body that each of its shapes is
	// on, all on the first one without it, and only a compound has several. The other bodies start where the first one is and as fast, as
	// that is their place at rest, without the joints between them. Those to the world or to other actors go on, unless their body goes
	void SetCollider( unique<Collider> collider, const std::vector<u32>& bodies = {} );

	u32              GetBodyCount() const { return static_cast<u32>( m_Bodies.size() ); }
	const RigidBody& GetBody( u32 index = 0 ) const { return *m_Bodies[index]; }

	// Note: It is where the first body is. It can be changed until the actor has it, and then only by the functions below, which wake what
	// it touches
	bool            HasCollider() const { return m_Collider != nullptr; }
	const Collider& GetCollider() const { return *m_Collider; }

	// Note: Of every shape, but the flags of a single one. Without a collider they do nothing,
	// and the same ones again wake nothing
	void SetFriction( float friction );
	void SetRestitution( float restitution );
	void SetRollingFriction( float friction );
	void SetCollisionFlags( const CollisionFlags& flags );
	void SetShapeFlags( u32 shape, const CollisionFlags& flags );

	// Note: Those of its collider. The pose is in the space of the body it is on
	u32                   GetShapeCount() const { return static_cast<u32>( m_Shapes.size() ); }
	const RigidBody&      GetBodyOfShape( u32 shape ) const { return GetBody( m_Shapes[shape].body ); }
	const RigidTransform& GetShapePose( u32 shape ) const { return m_Shapes[shape].pose; }

	// Note: A lock, from any of its bodies to another one, of any actor, or to the world. It is removed with either body. Only this actor
	// knows about it, and a place in the world goes along when the actor's pose is set
	template <typename TJoint>
	TJoint& AddJoint( unique<TJoint> joint )
	{
		TJoint& added = *joint;
		KeepJoint( std::move( joint ) );
		return added;
	}
	void RemoveJoint( Joint& joint );

	// Note: In the order they were added
	u32          GetJointCount() const { return static_cast<u32>( m_Joints.size() ); }
	Joint&       GetJoint( u32 index ) { return *m_Joints[index]; }
	const Joint& GetJoint( u32 index ) const { return *m_Joints[index]; }

	// Note: Joins a body of it, the first, to one of the child. Asserts it can be one, as they are a tree, and it is only a lock otherwise
	template <typename TJoint>
	TJoint& AddChild( PhysicsActor& child, unique<TJoint> joint )
	{
		TJoint& added = *joint;
		KeepChild( child, std::move( joint ) );
		return added;
	}

	// Note: False for one that has a parent, and for itself or any one above it
	bool CanAddChild( const PhysicsActor& child ) const;

	// Note: Leaves it free, with the children it has
	void RemoveChild( PhysicsActor& child );

	// Note: In the order they were added
	const std::vector<ActorChild>& GetChildren() const { return m_Children; }

	// Note: The only one, null for the one at the top
	PhysicsActor* GetParent() const { return m_Parent; }

	// Note: The one that holds it to its parent, null without one
	Joint* GetParentJoint() const;

	// Note: Its bodies that touch right now go through each other, like two thighs, until they are made again. Otherwise they would
	// never stop pushing each other
	void                         IgnoreOverlaps();
	const std::vector<BodyPair>& GetIgnoredPairs() const { return m_IgnoredPairs; }

	// Note: Whether its bodies push each other when they touch, on by default. Those that a joint keeps from colliding never do
	bool SelfCollides() const { return m_bSelfCollides; }
	void SetSelfCollides( bool bSelfCollides );

	// Note: Its bodies sleep and wake together, also those that no joint holds
	bool IsAsleep() const { return GetBody().IsAsleep(); }
	void WakeUp();

	// Note: Whether it has taken a step while not Static
	bool HasSimulated() const { return GetBody().HasSimulated(); }

	// Note: For every body
	BodyType GetBodyType() const { return GetBody().GetType(); }
	void     SetBodyType( BodyType type );
	void     SetLockedRotation( bool bX, bool bY, bool bZ );
	void     SetCanSleep( bool bCanSleep );

	// Note: The whole one, that each body has a share of by its volume and density
	void  SetMass( float mass );
	float GetMass() const { return m_Mass; }

	// Note: The only one that is in the world, all the rest is in its space. Where its entity would be after the last step, and where to
	// draw it, between the last two
	const RigidTransform& GetPose() const { return m_Pose; }
	const RigidTransform& GetInterpolatedPose() const { return m_InterpolatedPose; }

	// Note: All its bodies go along as they are, at the same velocity in the world. GetPose stays ahead of it by as much as it was
	void SetInterpolatedPose( const RigidTransform& pose );

	// Note: Where the first body is from the actor's pose. Changing it moves that body, and SetCollider the others after it
	const RigidTransform& GetLocalPose() const { return GetBody().GetLocalPose(); }
	void                  SetLocalPose( const RigidTransform& pose );

	Vec3 GetCentroid() const;

	// Note: Of the whole actor. How fast its center of mass goes, and how fast its pose turns, in radians per second around its direction.
	// Setting one changes all its bodies by the same movement, so they go on moving between them as they were, like the wheels of a car
	Vec3 GetLinearVelocity() const;
	Vec3 GetAngularVelocity() const;
	void SetLinearVelocity( const Vec3& velocity );
	void SetAngularVelocity( const Vec3& velocity );

	// Note: Both at once, as if its bodies were one solid, so they stop moving between them
	void SetVelocity( const Vec3& linear, const Vec3& angular );

	// Note: The same, on top of the one it has right before the first step it takes while not Static
	void SetInitialVelocity( const Vec3& linear, const Vec3& angular );

	// Note: How fast a place in the world would move with it
	Vec3 GetVelocityAt( const Vec3& point ) const;

	// Note: Each body gets its share, so they all move as one solid. Call them every frame they push. They act for that frame's time,
	// whatever steps it takes
	void AddForce( const Vec3& force );
	void AddForceAt( const Vec3& force, const Vec3& point );
	void AddTorque( const Vec3& torque );

	// Note: Changes the velocity at once, also of all its bodies
	void ApplyImpulse( const Vec3& impulse );
	void ApplyImpulseAt( const Vec3& impulse, const Vec3& point );

	// Note: From here on, of one of its bodies. Where it is in the world, and where to draw it
	RigidTransform GetBodyPose( u32 body ) const;
	RigidTransform GetInterpolatedBodyPose( u32 body ) const;
	Vec3           GetBodyCentroid( u32 body ) const;

	// Note: How far it is from a place in the world, along the world's axes. Near it, it is as exact wherever both are
	RigidTransform GetBodyPoseFrom( u32 body, const Vec3& origin ) const;

	// Note: Where to draw it. The first one takes its actor with it, and any other only moves in it. It goes on at the same velocity
	void SetBodyPose( u32 body, const RigidTransform& pose );

	Vec3 GetBodyLinearVelocity( u32 body ) const;
	Vec3 GetBodyAngularVelocity( u32 body ) const;
	void SetBodyLinearVelocity( u32 body, const Vec3& velocity );
	void SetBodyAngularVelocity( u32 body, const Vec3& velocity );
	Vec3 GetBodyVelocityAt( u32 body, const Vec3& point ) const;

	// Note: The others only get it through the joints, like from a hit
	void AddBodyForce( u32 body, const Vec3& force );
	void AddBodyForceAt( u32 body, const Vec3& force, const Vec3& point );
	void AddBodyTorque( u32 body, const Vec3& torque );
	void ApplyBodyImpulse( u32 body, const Vec3& impulse );
	void ApplyBodyImpulseAt( u32 body, const Vec3& impulse, const Vec3& point );

	// Note: Its entity's, that it has while it exists and poses after the steps. Null when nothing moves the bones
	const Skeleton*  GetSkeleton() const { return m_Skeleton.get(); }
	void             SetSkeleton( unique<Skeleton> skeleton );
	unique<Skeleton> TakeSkeleton() { return std::move( m_Skeleton ); }

	// Note: The bone that each body moves, if any, and the scale its collider was made with, which the bones don't have. Set the
	// skeleton again afterwards
	void SetBones( const std::vector<u32>& bones, const Vec3& scale );

	// Note: Otherwise its skeleton is in the pose of the animation
	bool MovesBones() const;

	// Note: For this frame, shown once the steps are done
	void SetAnimationPose( const SkeletonPose& pose ) { m_AnimationPose = pose; }

	// Note: Its collider, over everything and where its entity is drawn, as the bodies can be a step ahead. Static in blue, kinematic in
	// pink, dynamic in green, darker while asleep, and orange when it resolves nothing. Each shape of a compound by its own flags
	void Editor_DebugDraw() const;

	// Note: The same, all of it in one color
	void Editor_DebugDraw( const Color& color, bool bDepthTest = true ) const;

private:
	friend class Joint;
	friend class PhysicsWorld;
	friend class Solver;

	struct Shape
	{
		u32            body = 0;
		RigidTransform pose;
	};

	explicit PhysicsActor( PhysicsWorld& world );

	// Note: Before it is destroyed
	void LeaveWorld();

	// Note: Those it already has are the same objects, so joints can go on pointing at them
	void UpdateBodies( u32 count );

	// Note: What each body has of the collider, while all of them are in their place at rest
	void AssignShapes( const std::vector<u32>& bodies );

	void KeepJoint( unique<Joint> joint );
	void KeepChild( PhysicsActor& child, unique<Joint> joint );
	void RemoveJointsBetweenBodies();

	// Note: And the children it holds
	void RemoveJointsOf( const RigidBody& body );
	void MoveJointsToWorld( const RigidTransform& previous );
	bool HasBody( const RigidBody* body ) const;

	void UpdateMass();

	// Note: Of all its bodies as one solid, in its space
	BodyMass GetWholeMass() const;

	// Note: To all its bodies, as one solid around its center of mass
	void AddVelocity( const Vec3& linear, const Vec3& angular );

	RigidBody& GetMutableBody( u32 index ) { return *m_Bodies[index]; }

	// Note: After anything of its collider changes, so those asleep notice
	void WakeAround();

	// Note: From the bodies or from the animation, the only one that decides it. The PhysicsWorld calls it after the functions below
	void                    UpdateSkeletonPose();
	void                    UpdateBonePosesFromBodies();
	void                    UpdateBonePosesFromAnimation();
	std::vector<BoneMatrix> GetBoneMatricesFromBodies() const;

	// Note: The box around its collider, as far as each body can get in a step and a bit more
	BoundingBox GetReachedBounds( float margin ) const;

	// Note: The PhysicsWorld's, in this order
	void StartSimulating();
	void UpdateColliderPosesFromBodies();
	void ShareStillTime();
	void StartStep();

	// Note: stepFraction is 0 at the step before the last and 1 at the last one
	void InterpolatePoses( float stepFraction );
	void UpdateEntityPose();

	// Note: One for each body, as the step leaves them, around the origin of the island
	void TakeFromSolver( const SolverBody* solved, const Vec3& origin );

	// Note: Where its pose would be, with the first body at a place
	RigidTransform GetPoseAroundBody( const RigidTransform& bodyPose ) const;

	// Note: The center of mass of all its bodies in its space, and how far that of one is from it, along the world's axes
	Vec3 GetLocalCentroid() const;
	Vec3 GetFromCentroid( const RigidBody& body ) const;

	PhysicsWorld&  m_World;
	PhysicsEntity* m_Entity = nullptr;
	float          m_Mass   = 1.0f;

	// Note: After the last step, after the one before, and between both
	RigidTransform m_Pose;
	RigidTransform m_PrevPose;
	RigidTransform m_InterpolatedPose;

	Vec3 m_InitialLinearVelocity;
	Vec3 m_InitialAngularVelocity;

	std::vector<unique<RigidBody>> m_Bodies;
	unique<Collider>               m_Collider;
	std::vector<Shape>             m_Shapes;
	std::vector<unique<Joint>>     m_Joints;
	std::vector<ActorChild>        m_Children;
	PhysicsActor*                  m_Parent = nullptr;

	// Note: Of the shapes on each body
	std::vector<MassProperties> m_MassProperties;

	// Note: Its place in the PhysicsWorld
	u32 m_Handle = 0;

	bool m_bSelfCollides = true;

	// Note: Its pose since the entity was told, and any of its bodies in it since the bones were posed
	bool m_bPoseChanged = false;
	bool m_bBodiesMoved = true;

	unique<Skeleton> m_Skeleton;
	SkeletonPose     m_AnimationPose;
	std::vector<u32> m_Bones;
	Vec3             m_BonesScale = Vec3::V_One;

	std::vector<BodyPair> m_IgnoredPairs;
};
