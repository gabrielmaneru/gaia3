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

// An actor held as part of another, like the cargo of a pickup or the next link of a chain
struct ActorChild
{
	PhysicsActor* actor = nullptr;

	// Note: From a body of the parent to a body of the child
	unique<Joint> joint;
};

struct BodyPair
{
	const RigidBody* first  = nullptr;
	const RigidBody* second = nullptr;
};

// One object of a PhysicsWorld, which creates and owns it. From outside it is a single collider. Inside it can have several bodies, each
// with some of the shapes, and the joints that hold them. The first body always exists, and never changes
class PhysicsActor
{
public:
	// Note: Null when no entity owns the actor
	PhysicsEntity* GetEntity() const { return m_Entity; }
	void           SetEntity( PhysicsEntity* entity ) { m_Entity = entity; }

	// Note: Replaces the collider, also to change its shape. Null removes it. bodies has the body index of each shape of a compound, and
	// without it all are on the first body. The other bodies start where the first one is, with its velocity. The joints between bodies are
	// removed, and the joints to the world or other actors stay while their body does
	void SetCollider( unique<Collider> collider, const std::vector<u32>& bodies = {} );

	u32              GetBodyCount() const { return static_cast<u32>( m_Bodies.size() ); }
	const RigidBody& GetBody( u32 index = 0 ) const { return *m_Bodies[index]; }

	// Note: Its space is the first body's. Once the actor has the collider, change it only with the functions below, which wake what it touches
	bool            HasCollider() const { return m_Collider != nullptr; }
	const Collider& GetCollider() const { return *m_Collider; }

	// Note: They set every shape, except SetShapeFlags. They do nothing without a collider, and setting the same value again wakes nothing
	void SetFriction( float friction );
	void SetRestitution( float restitution );
	void SetRollingFriction( float friction );
	void SetCollisionFlags( const CollisionFlags& flags );
	void SetShapeFlags( u32 shape, const CollisionFlags& flags );

	// Note: The shapes of the collider. Each pose is in the space of the shape's body
	u32                   GetShapeCount() const { return static_cast<u32>( m_Shapes.size() ); }
	const RigidBody&      GetBodyOfShape( u32 shape ) const { return GetBody( m_Shapes[shape].body ); }
	const RigidTransform& GetShapePose( u32 shape ) const { return m_Shapes[shape].pose; }

	// Note: Joins one of its bodies to another body of any actor, or to the world. The joint is removed when either body is. Only this actor
	// owns it, and when the actor is moved, a joint to the world moves with it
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

	// Note: Joins one of its bodies, the first of the joint, to a body of the child. Asserts CanAddChild
	template <typename TJoint>
	TJoint& AddChild( PhysicsActor& child, unique<TJoint> joint )
	{
		TJoint& added = *joint;
		KeepChild( child, std::move( joint ) );
		return added;
	}

	// Note: False when the child already has a parent, is this actor, or is above it in the tree
	bool CanAddChild( const PhysicsActor& child ) const;

	// Note: The child keeps its own children
	void RemoveChild( PhysicsActor& child );

	// Note: In the order they were added
	const std::vector<ActorChild>& GetChildren() const { return m_Children; }

	// Note: Null when it has no parent
	PhysicsActor* GetParent() const { return m_Parent; }

	// Note: The joint that holds the actor to its parent, null without a parent
	Joint* GetParentJoint() const;

	// Note: The bodies that overlap right now don't collide with each other, like the two thighs of a ragdoll, which would push each other all
	// the time. It lasts until the bodies are made again
	void                         IgnoreOverlaps();
	const std::vector<BodyPair>& GetIgnoredPairs() const { return m_IgnoredPairs; }

	// Note: Whether its bodies collide with each other, on by default. Bodies held by a joint only do when the joint says so
	bool SelfCollides() const { return m_bSelfCollides; }
	void SetSelfCollides( bool bSelfCollides );

	// Note: All the bodies of an actor sleep and wake together
	bool IsAsleep() const { return GetBody().IsAsleep(); }
	void WakeUp();

	// Note: Whether it has taken a step since it isn't Static
	bool HasSimulated() const { return GetBody().HasSimulated(); }

	// Note: The same for every body
	BodyType GetBodyType() const { return GetBody().GetType(); }
	void     SetBodyType( BodyType type );
	void     SetLockedRotation( bool bX, bool bY, bool bZ );
	void     SetCanSleep( bool bCanSleep );

	// Note: The mass of the whole actor. The bodies share it by their volume and density
	void  SetMass( float mass );
	float GetMass() const { return m_Mass; }

	// Note: The actor's place in the world, and everything else is relative to it. GetPose is after the last step, and GetInterpolatedPose,
	// between the last two steps, is where to draw it
	const RigidTransform& GetPose() const { return m_Pose; }
	const RigidTransform& GetInterpolatedPose() const { return m_InterpolatedPose; }

	// Note: Moves the whole actor, and the bodies keep their velocity. GetPose stays as far ahead of it as it was
	void SetInterpolatedPose( const RigidTransform& pose );

	// Note: The first body's place in the actor. SetLocalPose only moves that body, and SetCollider then puts the others around it
	const RigidTransform& GetLocalPose() const { return GetBody().GetLocalPose(); }
	void                  SetLocalPose( const RigidTransform& pose );

	Vec3 GetCentroid() const;

	// Note: Of the whole actor: how fast its center of mass moves, and how fast it turns, in radians per second. Setting one adds the same
	// change to every body, so what moves inside the actor goes on, like the wheels of a car
	Vec3 GetLinearVelocity() const;
	Vec3 GetAngularVelocity() const;
	void SetLinearVelocity( const Vec3& velocity );
	void SetAngularVelocity( const Vec3& velocity );

	// Note: Sets both as if the actor was one solid, so nothing moves inside it anymore
	void SetVelocity( const Vec3& linear, const Vec3& angular );

	// Note: The same, but added right before the first step it takes while not Static
	void SetInitialVelocity( const Vec3& linear, const Vec3& angular );

	// Note: How fast a point in the world would move if it was attached to the actor
	Vec3 GetVelocityAt( const Vec3& point ) const;

	// Note: The bodies share the force, so they move as one solid. It lasts for one frame, however many steps that has, so call it every frame
	void AddForce( const Vec3& force );
	void AddForceAt( const Vec3& force, const Vec3& point );
	void AddTorque( const Vec3& torque );

	// Note: Changes the velocity of the whole actor at once
	void ApplyImpulse( const Vec3& impulse );
	void ApplyImpulseAt( const Vec3& impulse, const Vec3& point );

	// Note: The functions from here on are for one body. These give its place in the world, and where to draw it
	RigidTransform GetBodyPose( u32 body ) const;
	RigidTransform GetInterpolatedBodyPose( u32 body ) const;
	Vec3           GetBodyCentroid( u32 body ) const;

	// Note: The body's place relative to a point of the world, along the world's axes. It is as exact far from the origin
	RigidTransform GetBodyPoseFrom( u32 body, const Vec3& origin ) const;

	// Note: Sets where the body is drawn, and it keeps its velocity. The first body moves the whole actor, and any other moves alone
	void SetBodyPose( u32 body, const RigidTransform& pose );

	Vec3 GetBodyLinearVelocity( u32 body ) const;
	Vec3 GetBodyAngularVelocity( u32 body ) const;
	void SetBodyLinearVelocity( u32 body, const Vec3& velocity );
	void SetBodyAngularVelocity( u32 body, const Vec3& velocity );
	Vec3 GetBodyVelocityAt( u32 body, const Vec3& point ) const;

	// Note: Only pushes this body, and the others feel it through the joints
	void AddBodyForce( u32 body, const Vec3& force );
	void AddBodyForceAt( u32 body, const Vec3& force, const Vec3& point );
	void AddBodyTorque( u32 body, const Vec3& torque );
	void ApplyBodyImpulse( u32 body, const Vec3& impulse );
	void ApplyBodyImpulseAt( u32 body, const Vec3& impulse, const Vec3& point );

	// Note: The actor has the entity's skeleton while it exists, and poses it after the steps. Null when the model has no bones to move
	const Skeleton*  GetSkeleton() const { return m_Skeleton.get(); }
	void             SetSkeleton( unique<Skeleton> skeleton );
	unique<Skeleton> TakeSkeleton() { return std::move( m_Skeleton ); }

	// Note: The bone that each body moves, and the collider's scale, which the bones don't have. Call SetSkeleton again afterwards
	void SetBones( const std::vector<u32>& bones, const Vec3& scale );

	// Note: Whether the bodies pose the skeleton. Otherwise the animation does
	bool MovesBones() const;

	// Note: The pose of this frame, used once the steps are done
	void SetAnimationPose( const SkeletonPose& pose ) { m_AnimationPose = pose; }

	// Note: Draws the collider over everything, where the entity is drawn. Static is blue, Kinematic pink and Dynamic green, darker when
	// asleep. What resolves nothing is orange. The shapes of a compound use their own flags
	void Editor_DebugDraw() const;

	// Note: The same, in a single color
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

	// Note: Called before the actor is destroyed
	void LeaveWorld();

	// Note: The bodies that stay are the same objects, so joints can keep their pointers
	void UpdateBodies( u32 count );

	// Note: Gives each body its shapes, with every body in its rest place
	void AssignShapes( const std::vector<u32>& bodies );

	void KeepJoint( unique<Joint> joint );
	void KeepChild( PhysicsActor& child, unique<Joint> joint );
	void RemoveJointsBetweenBodies();

	// Note: Also frees the children held by those joints
	void RemoveJointsOf( const RigidBody& body );
	void MoveJointsToWorld( const RigidTransform& previous );
	bool HasBody( const RigidBody* body ) const;

	void UpdateMass();

	// Note: The mass of all the bodies as one solid, in the actor's space
	BodyMass GetWholeMass() const;

	// Note: Adds the velocity to every body, as one solid around the center of mass
	void AddVelocity( const Vec3& linear, const Vec3& angular );

	RigidBody& GetMutableBody( u32 index ) { return *m_Bodies[index]; }

	// Note: Called after the collider changes, to wake what is around it
	void WakeAround();

	// Note: From the bodies or from the animation. The PhysicsWorld calls it, after the functions below
	void                    UpdateSkeletonPose();
	void                    UpdateBonePosesFromBodies();
	void                    UpdateBonePosesFromAnimation();
	std::vector<BoneMatrix> GetBoneMatricesFromBodies() const;

	// Note: The box around everything the collider can reach in one step, plus the margin
	BoundingBox GetReachedBounds( float margin ) const;

	// Note: The PhysicsWorld calls these, in this order
	void StartSimulating();
	void UpdateColliderPosesFromBodies();
	void ShareStillTime();
	void StartStep();

	// Note: stepFraction goes from 0, the step before the last, to 1, the last one
	void InterpolatePoses( float stepFraction );
	void UpdateEntityPose();

	// Note: solved has the actor's bodies after the step, relative to the origin of the island
	void TakeFromSolver( const SolverBody* solved, const Vec3& origin );

	// Note: The actor's pose that puts the first body at bodyPose
	RigidTransform GetPoseAroundBody( const RigidTransform& bodyPose ) const;

	// Note: The center of mass of the actor in its space, and how far a body's centroid is from it, along the world's axes
	Vec3 GetLocalCentroid() const;
	Vec3 GetFromCentroid( const RigidBody& body ) const;

	PhysicsWorld&  m_World;
	PhysicsEntity* m_Entity = nullptr;
	float          m_Mass   = 1.0f;

	// Note: After the last step, after the one before, and between the two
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

	// Note: The mass properties of the shapes on each body
	std::vector<MassProperties> m_MassProperties;

	// Note: Its index in the PhysicsWorld
	u32 m_Handle = 0;

	bool m_bSelfCollides = true;

	// Note: Whether the pose changed since the entity was told, and whether a body moved inside the actor since the bones were posed
	bool m_bPoseChanged = false;
	bool m_bBodiesMoved = true;

	unique<Skeleton> m_Skeleton;
	SkeletonPose     m_AnimationPose;
	std::vector<u32> m_Bones;
	Vec3             m_BonesScale = Vec3::V_One;

	std::vector<BodyPair> m_IgnoredPairs;
};
