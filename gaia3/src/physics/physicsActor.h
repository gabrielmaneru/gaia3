#pragma once

#include <animation/skeleton.h>
#include <core/types.h>
#include <math/rigidTransform.h>
#include <physics/collider/collider.h>
#include <physics/joints/joint.h>
#include <physics/rigidBody.h>

#include <utility>
#include <vector>

class PhysicsActor;
class PhysicsEntity;
class PhysicsWorld;

// What an actor holds as a part of it, like a pickup its cargo or a link of a chain the next one
struct ActorChild
{
	PhysicsActor* actor = nullptr;

	// Note: From a body of the parent to one of the child
	unique<Joint> joint;
};

// One whole thing of a PhysicsWorld, that makes it and owns it: a body for each of its colliders, and the joints that hold them. The
// first body is always there, also without colliders, and always the same
class PhysicsActor
{
public:
	// Note: Null when it is nobody's
	PhysicsEntity* GetEntity() const { return m_Entity; }
	void           SetEntity( PhysicsEntity* entity ) { m_Entity = entity; }

	// Note: Instead of the ones it had. The other bodies start again as UpdateShape says
	void SetCollider( unique<Collider> collider );
	void SetColliders( std::vector<unique<Collider>> colliders );

	// Note: Call it after changing the shape of any collider. The other bodies start again where the first one is and as fast, as that
	// is their place at rest, without the joints between them. Those to the world or to other actors go on, unless their body goes
	void UpdateShape();

	// Note: Call it after changing anything else of a collider, like its friction, so those asleep notice
	void WakeAround();

	u32              GetBodyCount() const { return static_cast<u32>( m_Bodies.size() ); }
	RigidBody&       GetBody( u32 index = 0 ) { return *m_Bodies[index]; }
	const RigidBody& GetBody( u32 index = 0 ) const { return *m_Bodies[index]; }

	// Note: Each one is of the body with its index
	u32             GetColliderCount() const { return static_cast<u32>( m_Colliders.size() ); }
	Collider&       GetCollider( u32 index = 0 ) { return *m_Colliders[index]; }
	const Collider& GetCollider( u32 index = 0 ) const { return *m_Colliders[index]; }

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
	void IgnoreOverlaps();

	// Note: For every body
	void SetBodyType( BodyType type );
	void SetLockedRotation( bool bX, bool bY, bool bZ );
	void SetCanSleep( bool bCanSleep );

	// Note: The whole one, that each body has a share of by its volume and density
	void  SetMass( float mass );
	float GetMass() const { return m_Mass; }

	// Note: Where its entity would be after the last step, and where to draw it, between the last two
	RigidTransform GetPose() const;
	RigidTransform GetInterpolatedPose() const;

	// Note: All its bodies go along as they are. GetPose can be ahead of it
	void SetInterpolatedPose( const RigidTransform& pose );

	// Note: Where the first body is from the actor's pose. Changing it moves that body, and UpdateShape the others after it
	const RigidTransform& GetLocalPose() const { return m_LocalPose; }
	void                  SetLocalPose( const RigidTransform& pose );

	// Note: Its entity's, that it has while it exists and poses after the steps. Null when nothing moves the bones
	const Skeleton*  GetSkeleton() const { return m_Skeleton.get(); }
	void             SetSkeleton( unique<Skeleton> skeleton );
	unique<Skeleton> TakeSkeleton() { return std::move( m_Skeleton ); }

	// Note: The bone that each body moves, if any, and the scale its colliders were made with, which the bones don't have. Set the
	// skeleton again afterwards
	void SetBones( const std::vector<u32>& bones, const Vec3& scale );

	// Note: Otherwise its skeleton is in the pose of the animation
	bool MovesBones() const;

	// Note: For this frame, shown once the steps are done
	void SetAnimationPose( const SkeletonPose& pose ) { m_AnimationPose = pose; }

	// Note: As if the bodies were one solid, around the center of mass of all of them
	void SetVelocity( const Vec3& linear, const Vec3& angular );

	// Note: The same, on top of the one it has right before the first step it takes while not Static
	void SetInitialVelocity( const Vec3& linear, const Vec3& angular );

	Vec3 GetCentroid() const;

private:
	friend class PhysicsWorld;

	explicit PhysicsActor( PhysicsWorld& world );

	// Note: Before it is destroyed
	void LeaveWorld();

	// Note: One for each collider. Those it already has are the same objects, so joints can go on pointing at them
	void UpdateBodies();
	void RemoveColliders();

	void KeepJoint( unique<Joint> joint );
	void KeepChild( PhysicsActor& child, unique<Joint> joint );
	void RemoveJointsBetweenBodies();

	// Note: And the children it holds
	void RemoveJointsOf( const RigidBody& body );
	void MoveJointsToWorld( const RigidTransform& movement );
	bool HasBody( const RigidBody* body ) const;

	void UpdateMass();

	// Note: From the bodies or from the animation, the only one that decides it. The PhysicsWorld calls it after the functions below
	void                    UpdateSkeletonPose();
	void                    UpdateBonePosesFromBodies();
	void                    UpdateBonePosesFromAnimation();
	std::vector<BoneMatrix> GetBoneMatricesFromBodies() const;

	// Note: For queries to find them where their bodies are. Wakes those that touched them and those near
	void UpdateColliderPosesAndWake();

	// Note: The PhysicsWorld's, in this order
	void StartSimulating();
	void InterpolateBodyPoses( float stepFraction );
	void UpdateEntityPoseFromBody();

	PhysicsWorld&  m_World;
	PhysicsEntity* m_Entity = nullptr;
	float          m_Mass   = 1.0f;
	RigidTransform m_LocalPose;
	Vec3           m_InitialLinearVelocity;
	Vec3           m_InitialAngularVelocity;

	std::vector<unique<RigidBody>> m_Bodies;
	std::vector<unique<Collider>>  m_Colliders;
	std::vector<unique<Joint>>     m_Joints;
	std::vector<ActorChild>        m_Children;
	PhysicsActor*                  m_Parent = nullptr;

	// Note: Since the entity was told, of the first body, and since the bones were posed, of any of them
	bool m_bPoseChanged = false;
	bool m_bBodiesMoved = true;

	unique<Skeleton> m_Skeleton;
	SkeletonPose     m_AnimationPose;
	std::vector<u32> m_Bones;
	Vec3             m_BonesScale = Vec3::V_One;

	std::vector<std::pair<const RigidBody*, const RigidBody*>> m_IgnoredPairs;
};
