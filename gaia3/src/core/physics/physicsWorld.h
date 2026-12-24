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

// Two actors close enough to touch
struct ActorPair
{
	PhysicsActor* first  = nullptr;
	PhysicsActor* second = nullptr;
};

struct QueryHit : RayHit
{
	PhysicsActor* actor = nullptr;

	// Note: The index of the shape that was hit, 0 when the collider isn't a compound. See PhysicsActor::GetBodyOfShape
	u32 shape = 0;
};

// Which actors a query finds. Each shape of a compound is filtered by its own flags
struct QueryFilter
{
	// Note: Only shapes that are any of these types and resolve something
	u32 types = CollisionFlags::kAll;

	// Note: Also finds the shapes that only detect, like a trigger zone
	bool bDetectors = false;

	// Note: An actor to skip, like the one that asks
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

// Owns the actors and simulates them in steps of a fixed length, so the same frames always give the same result
class PhysicsWorld
{
public:
	// Note: Steps per second. More steps are more stable but cost more
	static constexpr u32 kDefaultStepRate = 60;

	PhysicsWorld();
	~PhysicsWorld();

	// Note: The world owns the actor, which starts at the origin with a Dynamic body and no collider. This, DestroyActor and
	// PhysicsActor::SetCollider can't be called during Update, for example when an entity is told about a collision
	PhysicsActor* CreateActor();

	// Note: Also destroys the joints of other actors to it, and frees its children
	void DestroyActor( PhysicsActor* actor );

	// Note: In the order they were created. GetBodies and GetJoints follow the same order, and also give the joints that hold children
	const std::vector<unique<PhysicsActor>>& GetActors() const { return m_Actors; }
	std::vector<RigidBody*>                  GetBodies() const;
	std::vector<Joint*>                      GetJoints() const;

	// Note: On by default. Bodies that have been still for half a second sleep, which means they aren't simulated until something wakes them.
	// Bodies that touch or are joined sleep and wake together
	bool CanSleep() const { return m_bCanSleep; }
	void SetCanSleep( bool bCanSleep );

	// Note: The pairs of actors that can push each other, when the last step started. Their boxes overlap, some of their shapes resolve each
	// other, and at least one actor is Dynamic
	const std::vector<ActorPair>& GetPairs() const { return m_Pairs; }

	// Note: Where those pairs touch, and where the bodies of one actor touch each other, with the impulses of the step. For sleeping bodies,
	// they are from the last step that moved them
	const std::vector<Contact>& GetContacts() const { return m_Contacts; }

	// Note: The pairs of actors that touch and only detect each other, when the last step started. Two Static actors are never detected. A pair
	// can also be in GetPairs, through other shapes
	const std::vector<ActorPair>& GetDetectedPairs() const { return m_DetectedPairs; }

	// Note: Has every Dynamic body, when the last step started
	const std::vector<Island>& GetIslands() const { return m_Islands; }

	// Note: The trees of the broad phase, with a box around each actor that has a collider, a bit larger than it. Static and sleeping actors
	// are in the static tree
	const DynamicBvh& GetMovingTree() const { return m_MovingTree; }
	const DynamicBvh& GetStaticTree() const { return m_StaticTree; }

	// Note: Finds the nearest hit, see Collider::Raycast
	bool Raycast( const Ray& ray, float maxDistance, QueryHit& outHit, const QueryFilter& filter = {} ) const;

	// Note: Every actor that the collider would touch at pose, always in the same order
	std::vector<PhysicsActor*> Overlap( const Collider& collider, const RigidTransform& pose, const QueryFilter& filter = {} ) const;

	Vec3 GetGravity() const { return m_Gravity; }
	void SetGravity( const Vec3& gravity );

	const SolverSettings& GetSolverSettings() const { return m_Solver.GetSettings(); }
	void                  SetSolverSettings( const SolverSettings& settings ) { m_Solver.SetSettings( settings ); }

	void  SetStepRate( u32 stepsPerSecond );
	float GetStepTime() const { return m_Time.stepTime; }

	// Note: Takes as many whole steps as fit in the time passed, and keeps the rest for the next call. The actors are drawn between their last
	// two steps, so they move smoothly at any frame rate
	void Update( float deltaTime );

	// Note: Forgets the time kept for the next call. Asserts that there are no actors
	void Reset();

	u64 Editor_GetAsleepCount() const;

	// Note: The time each step took in the last update that had any, in milliseconds
	float Editor_GetStepCost() const { return m_Editor_StepCost; }

	// Note: Islands are a box, yellow when awake and gray when asleep. Trees are the box of every node, cyan for the moving tree and gray for
	// the static one, fainter when the node isn't a leaf
	void Editor_DebugDraw( const PhysicsDrawSettings& settings ) const;

private:
	friend class PhysicsActor;

	// Splits the time of the frames into steps
	struct PhysicsTime
	{
		float stepTime     = 1.0f / kDefaultStepRate;
		float pendingTime  = 0.0f; // Waiting for the next step
		float gatheredTime = 0.0f; // Since the last step, only counting whole frames. It is how long the forces have pushed

		void  Advance( float deltaTime );
		bool  HasStep() const { return pendingTime >= stepTime; }
		float GetStepFraction() const { return pendingTime / stepTime; }

		// Note: Returns false when there isn't enough time left for a step
		bool TakeStep();
		void Reset();
	};

	static constexpr u32 kNoNode = ~0u;

	// An actor's place in the broad phase
	struct ActorLeaf
	{
		// Note: Null when the place is free
		PhysicsActor* actor = nullptr;

		// Note: The node in the moving or static tree, kNoNode without a collider
		u32  node    = kNoNode;
		bool bMoving = false;

		// Note: Covers all that the collider can reach in the next step
		BoundingBox bounds;
	};

	// Note: Actors call these when they change. They also remove the joints of other actors to the bodies that go
	void RemoveCollider( PhysicsActor& actor );

	// Note: Called before a collider changes its shapes. Wakes what touched it
	void RemoveContacts( PhysicsActor& actor );
	void RemoveBody( RigidBody& body );

	// Note: Called after a collider or its bodies move, so queries find them. The steps do it for actors that can move
	void UpdateColliderAndWake( PhysicsActor& actor );

	// Note: Called after any other change of the collider. Wakes the actor, or what is around it when it can't move
	void WakeAround( PhysicsActor& actor );

	// Note: bodies has those of every actor, and is made once per update
	void TakeSteps( const std::vector<RigidBody*>& bodies );

	// Note: From here on, bodies has no Static ones, as there can be many
	void Step( const std::vector<RigidBody*>& bodies );

	// Note: Updates the poses of the shapes and the trees from where the bodies are
	void UpdateCollidersFromBodies();
	void UpdateColliderFromBodies( PhysicsActor& actor );
	void FindPairs();

	// Note: Contacts that were in the last step keep their impulses
	void FindContacts();

	// Note: first and second can be the same actor, for the contacts between its bodies
	void AddActorContacts( PhysicsActor& first, PhysicsActor& second, const LastImpulses& lastImpulses );

	// Note: Uses the contacts of the last step, and then those of this one. Wakes the islands with a body that isn't at rest
	void FindIslands( const std::vector<RigidBody*>& bodies );
	void SleepAtRest( const std::vector<RigidBody*>& bodies );

	// Note: Solves each island that is awake, and then moves the Kinematic bodies, as one can touch several islands
	void SolveIslands();

	void WakeAll();

	// Note: Wakes every actor that touched it in the last step, also those that were only detected
	void WakeTouching( const PhysicsActor& actor );
	void WakeTouching( const RigidBody& body );

	// Note: Whether neither has moved since the last step, so their contacts are the same
	bool AreAsleep( const PhysicsActor& first, const PhysicsActor& second ) const;

	// Note: Finds which candidates really touch, and tells both actors when that changes
	void UpdateDetections();

	DynamicBvh& GetTree( bool bMoving ) { return bMoving ? m_MovingTree : m_StaticTree; }

	std::vector<unique<PhysicsActor>> m_Actors;

	// Note: The trees use an actor's index here as its handle. The place of a destroyed actor is free for the next one
	std::vector<ActorLeaf> m_Leaves;
	std::vector<u32>       m_FreeHandles;
	std::vector<ActorPair> m_Pairs;
	std::vector<Contact>   m_Contacts;
	std::vector<ActorPair> m_DetectedPairs;
	std::vector<Island>    m_Islands;

	// Note: Actors close enough to detect each other, for UpdateDetections
	std::vector<ActorPair> m_DetectCandidates;

	// Note: Two trees, so that static actors next to each other are never compared
	DynamicBvh m_MovingTree;
	DynamicBvh m_StaticTree;

	Vec3        m_Gravity = Vec3( 0.0f, -9.81f, 0.0f );
	Solver      m_Solver;
	PhysicsTime m_Time;
	bool        m_bUpdating       = false;
	float       m_Editor_StepCost = 0.0f;
	bool        m_bCanSleep       = true;
};
