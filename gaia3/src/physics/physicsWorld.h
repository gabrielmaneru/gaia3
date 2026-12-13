#pragma once

#include <core/types.h>
#include <math/geometry/raycast.h>
#include <math/rigidTransform.h>
#include <math/shapes/ray.h>
#include <math/spatial/dynamicBvh.h>
#include <math/vector.h>
#include <physics/collisionFlags.h>
#include <physics/contacts/contact.h>
#include <physics/solver/solver.h>

#include <vector>

class Collider;
class RigidBody;
struct ColliderShape;

// Two colliders near enough to touch
struct ColliderPair
{
	Collider* first  = nullptr;
	Collider* second = nullptr;
};

struct QueryHit : RayHit
{
	Collider* collider = nullptr;
};

// Which colliders a query finds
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
	void RemoveBody( RigidBody* body );

	const std::vector<RigidBody*>& GetBodies() const { return m_Bodies; }

	// Note: The same for a collider. One without a body never moves
	void AddCollider( Collider* collider );
	void RemoveCollider( Collider* collider );

	std::vector<Collider*> GetColliders() const;

	// Note: After its shape or pose changes, and also its body's pose for queries to find it there. Steps update those
	// with a body
	void UpdateCollider( Collider* collider );

	// Note: As the last step started. The boxes around them overlap, both resolve each other, and at least one is
	// Dynamic, as nothing pushes the others
	const std::vector<ColliderPair>& GetPairs() const { return m_Pairs; }

	// Note: Where those pairs touch, also as the last step started, and what that step pushed them apart with
	const std::vector<Contact>& GetContacts() const { return m_Contacts; }

	// Note: Those that touch and whose response is Detect, as the last step started. At least one has to move, so two
	// Static ones are never found
	const std::vector<ColliderPair>& GetDetectedPairs() const { return m_DetectedPairs; }

	// Note: The broad phase's, where each collider's handle is in a box a bit larger than it. Those without a Dynamic or
	// Kinematic body are in the static one
	const DynamicBvh& GetMovingTree() const { return m_MovingTree; }
	const DynamicBvh& GetStaticTree() const { return m_StaticTree; }

	// Note: The nearest along the ray, see RaycastShape
	bool Raycast( const Ray& ray, float maxDistance, QueryHit& outHit, const QueryFilter& filter = {} ) const;

	// Note: The first one a shape touches as it moves along a unit direction, see CastShape. A mesh can't be cast
	bool ShapeCast( const ColliderShape& shape, const RigidTransform& pose, const Vec3& direction, float maxDistance, QueryHit& outHit, const QueryFilter& filter = {} ) const;

	// Note: Every one that touches the shape, always in the same order
	std::vector<Collider*> Overlap( const ColliderShape& shape, const RigidTransform& pose, const QueryFilter& filter = {} ) const;

	Vec3 GetGravity() const { return m_Gravity; }
	void SetGravity( const Vec3& gravity ) { m_Gravity = gravity; }

	const SolverSettings& GetSolverSettings() const { return m_Solver.GetSettings(); }
	void                  SetSolverSettings( const SolverSettings& settings ) { m_Solver.SetSettings( settings ); }

	void  SetStepRate( u32 stepsPerSecond );
	float GetStepTime() const { return m_Time.stepTime; }

	// Note: Takes the whole steps that fit in the time passed, and leaves the rest for the next call. Bodies are drawn
	// between their last two steps, by how much of the next one has passed, so they move evenly whatever the frames
	void Update( float deltaTime );

	// Note: Forgets the time left for the next call. Asserts every body and collider was removed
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

	// Note: Those that already touched in the last step keep what they pushed with
	void FindContacts();

	// Note: Those near enough that really touch. Tells both of each pair what changed since the last step
	void UpdateDetections();

	// Note: Nearest first over both trees. testFn( collider, distance, outHit ) is a RaycastShape or a CastShape
	template <typename TestFn>
	bool FindNearest( const Ray& ray, const Vec3& halfSize, float maxDistance, const QueryFilter& filter, QueryHit& outHit, TestFn&& testFn ) const;

	DynamicBvh& GetTree( bool bMoving ) { return bMoving ? m_MovingTree : m_StaticTree; }

	std::vector<RigidBody*> m_Bodies;

	// Note: Trees know a collider by its handle, its place here, so a removed one leaves a null for the next one added
	std::vector<Collider*>    m_Colliders;
	std::vector<u32>          m_FreeHandles;
	std::vector<ColliderPair> m_Pairs;
	std::vector<Contact>      m_Contacts;
	std::vector<ColliderPair> m_DetectedPairs;

	// Note: Near enough to touch, for UpdateDetections
	std::vector<ColliderPair> m_DetectCandidates;

	// Note: Apart, so the many static colliders next to each other are never paired
	DynamicBvh m_MovingTree;
	DynamicBvh m_StaticTree;

	Vec3        m_Gravity = Vec3( 0.0f, -9.81f, 0.0f );
	Solver      m_Solver;
	PhysicsTime m_Time;
};
