#pragma once

#include <core/types.h>
#include <math/geometry/raycast.h>
#include <math/shapes/ray.h>
#include <math/spatial/dynamicBvh.h>
#include <math/vector.h>
#include <physics/collisionFlags.h>
#include <physics/islandFinder.h>
#include <physics/solver/solver.h>

#include <set>
#include <utility>
#include <vector>

class Collider;
class Joint;
class PhysicsActor;
class RigidBody;

// Two colliders near enough to touch
struct ColliderPair
{
	Collider* first  = nullptr;
	Collider* second = nullptr;
};

struct QueryHit : RayHit
{
	Collider* collider = nullptr;

	// Note: Which one of the collider's, always 0 for one that isn't a compound
	u32 shape = 0;
};

// Which colliders a query finds, and which shapes of a compound, each by its own flags
struct QueryFilter
{
	// Note: Those with any of these types that resolve something, as the rest isn't solid
	u32 types = CollisionFlags::kAll;

	// Note: Also those that only detect, like a zone
	bool bDetectors = false;

	// Note: Like the one of whoever asks
	const Collider* ignored = nullptr;
};

// Made of actors, whose bodies it moves in steps of the same length, however long each frame is, so the same frames give the same result
class PhysicsWorld
{
public:
	// Note: Steps per second. More are steadier and cost more
	static constexpr u32 kDefaultStepRate = 60;

	PhysicsWorld();
	~PhysicsWorld();

	// Note: The world owns it. It starts with a Dynamic body at the origin, without colliders
	PhysicsActor* CreateActor();

	// Note: And the joints of others to it. Its children are left free
	void DestroyActor( PhysicsActor* actor );

	// Note: In the order they were created, which is also the order of what each one has. The joints are its own and those to its children
	const std::vector<unique<PhysicsActor>>& GetActors() const { return m_Actors; }
	std::vector<RigidBody*>                  GetBodies() const;
	std::vector<Collider*>                   GetColliders() const;
	std::vector<Joint*>                      GetJoints() const;

	// Note: On by default, so bodies that have been still for half a second aren't simulated until something wakes them. Those
	// that touch or are joined sleep and wake together
	bool CanSleep() const { return m_bCanSleep; }
	void SetCanSleep( bool bCanSleep );

	// Note: As the last step started. The boxes around them overlap, both resolve each other, or some shape of each, at least
	// one is Dynamic, as nothing pushes the others, and they aren't ignored
	const std::vector<ColliderPair>& GetPairs() const { return m_Pairs; }

	// Note: Where those pairs touch, also as the last step started, and what that step pushed them apart with. Between those
	// asleep, the last step that moved them
	const std::vector<Contact>& GetContacts() const { return m_Contacts; }

	// Note: Those that touch and whose response is Detect, as the last step started. At least one has to move, so two
	// Static ones are never found. Compounds can also be in GetPairs, with other shapes
	const std::vector<ColliderPair>& GetDetectedPairs() const { return m_DetectedPairs; }

	// Note: Of every Dynamic body, as the last step started
	const std::vector<Island>& GetIslands() const { return m_Islands; }

	// Note: The broad phase's, where each collider's handle is in a box a bit larger than it. Those with a Static body, or with one
	// asleep, are in the static one
	const DynamicBvh& GetMovingTree() const { return m_MovingTree; }
	const DynamicBvh& GetStaticTree() const { return m_StaticTree; }

	// Note: The nearest along the ray, see Collider::Raycast
	bool Raycast( const Ray& ray, float maxDistance, QueryHit& outHit, const QueryFilter& filter = {} ) const;

	// Note: Every one that touches the collider, which can be a loose one, always in the same order
	std::vector<Collider*> Overlap( const Collider& collider, const QueryFilter& filter = {} ) const;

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

	// Note: What an actor tells when it changes
	void AddCollider( Collider* collider );
	void RemoveCollider( Collider* collider );

	// Note: And its joints, whichever actor has them
	void RemoveBody( RigidBody& body );

	// Note: After its size or its body's pose changes, for queries to find it there. Steps update those that can move
	void UpdateColliderPoseAndWake( Collider* collider );

	// Note: After anything else of it changes. Wakes its body, or those near one that nothing moves
	void WakeAround( const Collider& collider );

	// Note: The bodies are those of every actor, gathered once for the whole update
	void TakeSteps( const std::vector<RigidBody*>& bodies );

	// Note: From here on only those that aren't Static, as there can be many that never move
	void Step( const std::vector<RigidBody*>& bodies );

	// Note: To where their bodies are now
	void UpdateColliderPosesFromBodies();
	void FindPairs();

	// Note: Also those that a joint keeps from colliding, in both orders
	std::set<std::pair<const RigidBody*, const RigidBody*>> GetIgnoredPairs() const;

	// Note: Those that already touched in the last step keep what they pushed with
	void FindContacts();

	// Note: From those that touched in the last step, and then in this one. Wakes those with a body that isn't at rest
	void FindIslands( const std::vector<RigidBody*>& bodies );
	void SleepAtRest( const std::vector<RigidBody*>& bodies );

	void WakeAll();

	// Note: Every body that touched it in the last step, also those it only detected
	void WakeTouching( const RigidBody& body );
	void WakeTouching( const Collider* collider );

	void UpdateColliderPoseFromBody( Collider* collider );

	// Note: Whether neither has moved since the last step, so they touch as they did
	static bool AreAsleep( const Collider& first, const Collider& second );

	// Note: Those near enough that really touch. Tells both of each pair what changed since the last step
	void UpdateDetections();

	DynamicBvh& GetTree( bool bMoving ) { return bMoving ? m_MovingTree : m_StaticTree; }

	std::vector<unique<PhysicsActor>> m_Actors;

	// Note: Trees know a collider by its handle, its place here, so a removed one leaves a null for the next one added
	std::vector<Collider*>    m_Colliders;
	std::vector<u32>          m_FreeHandles;
	std::vector<ColliderPair> m_Pairs;
	std::vector<Contact>      m_Contacts;
	std::vector<ColliderPair> m_DetectedPairs;
	std::vector<Island>       m_Islands;

	// Note: Near enough to touch, for UpdateDetections
	std::vector<ColliderPair> m_DetectCandidates;

	// Note: Apart, so the many static colliders next to each other are never paired
	DynamicBvh m_MovingTree;
	DynamicBvh m_StaticTree;

	Vec3        m_Gravity = Vec3( 0.0f, -9.81f, 0.0f );
	Solver      m_Solver;
	PhysicsTime m_Time;
	float       m_Editor_StepCost = 0.0f;
	bool        m_bCanSleep       = true;
};
