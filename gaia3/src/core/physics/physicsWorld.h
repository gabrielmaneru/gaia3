#pragma once

#include <core/math/boundingBox.h>
#include <core/math/geometry/raycast.h>
#include <core/math/shapes/ray.h>
#include <core/math/spatial/dynamicBvh.h>
#include <core/math/vector.h>
#include <core/physics/collisionFlags.h>
#include <core/physics/islandFinder.h>
#include <core/physics/solver/solver.h>
#include <core/system/types.h>

#include <vector>

class Collider;
class Joint;
class LastImpulses;
class PhysicsActor;
class RigidBody;
struct RigidTransform;

// Two actors near enough to touch
struct ActorPair
{
	PhysicsActor* first  = nullptr;
	PhysicsActor* second = nullptr;
};

struct QueryHit : RayHit
{
	PhysicsActor* actor = nullptr;

	// Note: Which one of its collider's, always 0 for one that isn't a compound. See PhysicsActor::GetBodyOfShape
	u32 shape = 0;
};

// Which actors a query finds, by their collider, and which shapes of a compound, each by its own flags
struct QueryFilter
{
	// Note: Those with any of these types that resolve something, as the rest isn't solid
	u32 types = CollisionFlags::kAll;

	// Note: Also those that only detect, like a zone
	bool bDetectors = false;

	// Note: Like the one that asks
	const PhysicsActor* ignored = nullptr;
};

// What PhysicsWorld::Editor_DebugDraw shows
struct PhysicsDrawSettings
{
	bool bColliders = false;
	bool bContacts  = false;
	bool bIslands   = false;
	bool bJoints    = false;
	bool bTrees     = false;
};

// Made of actors, whose bodies it moves in steps of the same length, however long each frame is, so the same frames give the same result
class PhysicsWorld
{
public:
	// Note: Steps per second. More are steadier and cost more
	static constexpr u32 kDefaultStepRate = 60;

	PhysicsWorld();
	~PhysicsWorld();

	// Note: Neither can be called in the middle of Update, nor PhysicsActor::SetCollider, like by an entity that is told something. The world
	// owns it. It starts with a Dynamic body at the origin, without a collider
	PhysicsActor* CreateActor();

	// Note: And the joints of others to it. Its children are left free
	void DestroyActor( PhysicsActor* actor );

	// Note: In the order they were created, which is also the order of what each one has. The joints are its own and those to its children
	const std::vector<unique<PhysicsActor>>& GetActors() const { return m_Actors; }
	std::vector<RigidBody*>                  GetBodies() const;
	std::vector<Joint*>                      GetJoints() const;

	// Note: On by default, so bodies that have been still for half a second aren't simulated until something wakes them. Those
	// that touch or are joined sleep and wake together
	bool CanSleep() const { return m_bCanSleep; }
	void SetCanSleep( bool bCanSleep );

	// Note: As the last step started. The boxes around them overlap, some shapes of both resolve each other on bodies that nothing keeps
	// from colliding, and at least one is Dynamic, as nothing pushes the others
	const std::vector<ActorPair>& GetPairs() const { return m_Pairs; }

	// Note: Where those pairs touch, and the bodies of an actor each other, also as the last step started, and what that step pushed them
	// apart with. Between those asleep, the last step that moved them
	const std::vector<Contact>& GetContacts() const { return m_Contacts; }

	// Note: Those that touch and whose response is Detect, as the last step started. At least one has to move, so two
	// Static ones are never found. They can also be in GetPairs, by other shapes
	const std::vector<ActorPair>& GetDetectedPairs() const { return m_DetectedPairs; }

	// Note: Of every Dynamic body, as the last step started
	const std::vector<Island>& GetIslands() const { return m_Islands; }

	// Note: The broad phase's, where the handle of each actor with a collider is in a box a bit larger than it. Those Static or asleep
	// are in the static one
	const DynamicBvh& GetMovingTree() const { return m_MovingTree; }
	const DynamicBvh& GetStaticTree() const { return m_StaticTree; }

	// Note: The nearest along the ray, see Collider::Raycast
	bool Raycast( const Ray& ray, float maxDistance, QueryHit& outHit, const QueryFilter& filter = {} ) const;

	// Note: Every one that a collider would touch at pose, always in the same order
	std::vector<PhysicsActor*> Overlap( const Collider& collider, const RigidTransform& pose, const QueryFilter& filter = {} ) const;

	Vec3 GetGravity() const { return m_Gravity; }
	void SetGravity( const Vec3& gravity );

	const SolverSettings& GetSolverSettings() const { return m_Solver.GetSettings(); }
	void                  SetSolverSettings( const SolverSettings& settings ) { m_Solver.SetSettings( settings ); }

	void  SetStepRate( u32 stepsPerSecond );
	float GetStepTime() const { return m_Time.stepTime; }

	// Note: Takes the whole steps that fit in the time passed, and leaves the rest for the next call. Bodies are drawn
	// between their last two steps, by how much of the next one has passed, so they move evenly whatever the frames
	void Update( float deltaTime );

	// Note: Forgets the time left for the next call. Asserts every actor was destroyed
	void Reset();

	u64 Editor_GetAsleepCount() const;

	// Note: How long each step of the last update that took any needed to work out, in milliseconds
	float Editor_GetStepCost() const { return m_Editor_StepCost; }

	// Note: The islands as a box around each, gray for those asleep and yellow for the others. The trees as the box of every node, fainter
	// for those that aren't a leaf, gray for the static one and cyan for the moving one
	void Editor_DebugDraw( const PhysicsDrawSettings& settings ) const;

private:
	friend class PhysicsActor;

	// Splits the time passed into steps
	struct PhysicsTime
	{
		float stepTime     = 1.0f / kDefaultStepRate;
		float pendingTime  = 0.0f; // Not stepped yet
		float gatheredTime = 0.0f; // Since the last step, whole frames that forces pushed for

		void  Advance( float deltaTime );
		bool  HasStep() const { return pendingTime >= stepTime; }
		float GetStepFraction() const { return pendingTime / stepTime; }

		// Note: False once no whole step is left
		bool TakeStep();
		void Reset();
	};

	static constexpr u32 kNoNode = ~0u;

	// Where the collider of an actor is in the broad phase
	struct ActorLeaf
	{
		// Note: Null for a place that is free
		PhysicsActor* actor = nullptr;

		// Note: Of the moving tree or of the static one, kNoNode without a collider
		u32  node    = kNoNode;
		bool bMoving = false;

		// Note: As far as it can get in the next step, so two of them overlap wherever they are near enough for a contact
		BoundingBox bounds;
	};

	// Note: What an actor tells when it changes. A body's joints go with it, whichever actor has them
	void RemoveCollider( PhysicsActor& actor );

	// Note: Those of a collider that is about to change, as its shapes are others. Wakes what touched it
	void RemoveContacts( PhysicsActor& actor );
	void RemoveBody( RigidBody& body );

	// Note: After its collider or the pose of its bodies changes, for queries to find it there. Steps update those that can move
	void UpdateColliderAndWake( PhysicsActor& actor );

	// Note: After anything else of its collider changes. Wakes it, or those near one that nothing moves
	void WakeAround( PhysicsActor& actor );

	// Note: The bodies are those of every actor, gathered once for the whole update
	void TakeSteps( const std::vector<RigidBody*>& bodies );

	// Note: From here on only those that aren't Static, as there can be many that never move
	void Step( const std::vector<RigidBody*>& bodies );

	// Note: The poses of their shapes and their place in the trees, from where their bodies are now
	void UpdateCollidersFromBodies();
	void UpdateColliderFromBodies( PhysicsActor& actor );
	void FindPairs();

	// Note: Those that already touched in the last step keep what they pushed with
	void FindContacts();

	// Note: Also of one and itself, between its bodies
	void AddActorContacts( PhysicsActor& first, PhysicsActor& second, const LastImpulses& lastImpulses );

	// Note: From those that touched in the last step, and then in this one. Wakes those with a body that isn't at rest
	void FindIslands( const std::vector<RigidBody*>& bodies );
	void SleepAtRest( const std::vector<RigidBody*>& bodies );

	// Note: Moves each one that is awake by itself, and then what is Kinematic, which can touch several
	void SolveIslands();

	void WakeAll();

	// Note: Every one that touched it in the last step, also those it only detected
	void WakeTouching( const PhysicsActor& actor );
	void WakeTouching( const RigidBody& body );

	// Note: Whether neither has moved since the last step, so they touch as they did
	bool AreAsleep( const PhysicsActor& first, const PhysicsActor& second ) const;

	// Note: Those near enough that really touch. Tells both of each pair what changed since the last step
	void UpdateDetections();

	DynamicBvh& GetTree( bool bMoving ) { return bMoving ? m_MovingTree : m_StaticTree; }

	std::vector<unique<PhysicsActor>> m_Actors;

	// Note: Trees know an actor by its handle, its place here, so a destroyed one leaves it free for the next one
	std::vector<ActorLeaf> m_Leaves;
	std::vector<u32>       m_FreeHandles;
	std::vector<ActorPair> m_Pairs;
	std::vector<Contact>   m_Contacts;
	std::vector<ActorPair> m_DetectedPairs;
	std::vector<Island>    m_Islands;

	// Note: Near enough to touch, for UpdateDetections
	std::vector<ActorPair> m_DetectCandidates;

	// Note: Apart, so the many static ones next to each other are never paired
	DynamicBvh m_MovingTree;
	DynamicBvh m_StaticTree;

	Vec3        m_Gravity = Vec3( 0.0f, -9.81f, 0.0f );
	Solver      m_Solver;
	PhysicsTime m_Time;
	bool        m_bUpdating       = false;
	float       m_Editor_StepCost = 0.0f;
	bool        m_bCanSleep       = true;
};
