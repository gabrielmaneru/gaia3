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
class RigidBody;

// Two colliders near enough to touch
struct ColliderPair
{
	Collider* first  = nullptr;
	Collider* second = nullptr;
};

struct QueryHit : RayHit
{
	// Note: Not of a compound
	static constexpr u32 kNoShape = ~0u;

	Collider* collider = nullptr;
	u32       shape    = kNoShape;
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

// Moves its bodies in steps of the same length, however long each frame is, so the same frames give the same result
class PhysicsWorld
{
public:
	// Note: Steps per second. More are steadier and cost more
	static constexpr u32 kDefaultStepRate = 60;

	// Note: The body isn't owned, remove it before it is destroyed
	void AddBody( RigidBody* body );

	// Note: And its joints and ignored pairs
	void RemoveBody( RigidBody* body );

	const std::vector<RigidBody*>& GetBodies() const { return m_Bodies; }

	// Note: The same for a collider. One without a body never moves
	void AddCollider( Collider* collider );
	void RemoveCollider( Collider* collider );

	std::vector<Collider*> GetColliders() const;

	// Note: The same for a joint. Its bodies have to be in the world already
	void AddJoint( Joint* joint );
	void RemoveJoint( Joint* joint );

	const std::vector<Joint*>& GetJoints() const { return m_Joints; }

	// Note: Both go through each other, like two parts that overlap. They can still detect each other
	void IgnorePair( RigidBody* first, RigidBody* second );

	// Note: After its size or pose changes, and also its body's pose for queries to find it there. Steps update those
	// with a body that is awake
	void UpdateCollider( Collider* collider );

	// Note: After anything else of it changes, like its friction. Wakes its body, or those near one that nothing moves
	void WakeAround( const Collider& collider );

	// Note: On by default, so bodies that have been still for half a second aren't simulated until something wakes them. Those
	// that touch or are joined sleep and wake together
	bool CanSleep() const { return m_bCanSleep; }
	void SetCanSleep( bool bCanSleep );
	u64  GetAsleepCount() const;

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

	// Note: The broad phase's, where each collider's handle is in a box a bit larger than it. Those without a Dynamic or
	// Kinematic body, or with one asleep, are in the static one
	const DynamicBvh& GetMovingTree() const { return m_MovingTree; }
	const DynamicBvh& GetStaticTree() const { return m_StaticTree; }

	// Note: The nearest along the ray, see Collider::Raycast
	bool Raycast( const Ray& ray, float maxDistance, QueryHit& outHit, const QueryFilter& filter = {} ) const;

	// Note: Every one that touches the collider, which doesn't need to be in the world, always in the same order
	std::vector<Collider*> Overlap( const Collider& collider, const QueryFilter& filter = {} ) const;

	Vec3 GetGravity() const { return m_Gravity; }
	void SetGravity( const Vec3& gravity );

	const SolverSettings& GetSolverSettings() const { return m_Solver.GetSettings(); }
	void                  SetSolverSettings( const SolverSettings& settings ) { m_Solver.SetSettings( settings ); }

	void  SetStepRate( u32 stepsPerSecond );
	float GetStepTime() const { return m_Time.stepTime; }

	// Note: How long each step of the last update that took any needed to work out, in milliseconds
	float GetStepCost() const { return m_StepCost; }

	// Note: Takes the whole steps that fit in the time passed, and leaves the rest for the next call. Bodies are drawn
	// between their last two steps, by how much of the next one has passed, so they move evenly whatever the frames
	void Update( float deltaTime );

	// Note: Forgets the time left for the next call. Asserts every body, collider and joint was removed
	void Reset();

private:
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

	void TakeSteps();
	void Step();

	// Note: Those with a body, to where it is now
	void UpdateColliders();
	void FindPairs();

	// Note: Also those that a joint keeps from colliding, in both orders
	std::set<std::pair<const RigidBody*, const RigidBody*>> GetIgnoredPairs() const;

	// Note: Those that already touched in the last step keep what they pushed with
	void FindContacts();

	// Note: From those that touched in the last step, and then in this one. Wakes those with a body that isn't at rest
	void FindIslands();
	void SleepAtRest();

	void WakeAll();

	// Note: Every body that touched it in the last step, also those it only detected
	void WakeTouching( const RigidBody* body );
	void WakeTouching( const Collider* collider );

	void PlaceCollider( Collider* collider );

	// Note: Whether neither has moved since the last step, so they touch as they did
	static bool AreAsleep( const Collider& first, const Collider& second );

	// Note: Those near enough that really touch. Tells both of each pair what changed since the last step
	void UpdateDetections();

	DynamicBvh& GetTree( bool bMoving ) { return bMoving ? m_MovingTree : m_StaticTree; }

	std::vector<RigidBody*> m_Bodies;
	std::vector<Joint*>     m_Joints;

	std::vector<std::pair<const RigidBody*, const RigidBody*>> m_IgnoredPairs;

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
	float       m_StepCost  = 0.0f;
	bool        m_bCanSleep = true;
};
