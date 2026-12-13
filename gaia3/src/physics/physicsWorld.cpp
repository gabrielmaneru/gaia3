#include "physicsWorld.h"

#include <core/log.h>
#include <math/geometry/intersection.h>
#include <math/mathHelpers.h>
#include <physics/collider.h>
#include <physics/contacts/contacts.h>
#include <physics/queries/shapeQueries.h>
#include <physics/rigidBody.h>

#include <algorithm>
#include <iterator>
#include <map>
#include <tuple>

namespace
{
bool HasBodyOfType( const Collider& collider, BodyType type )
{
	return collider.GetBody() != nullptr && collider.GetBody()->GetType() == type;
}

bool IsFound( const Collider& collider, const QueryFilter& filter )
{
	const CollisionFlags& flags = collider.GetCollisionFlags();
	if( &collider == filter.ignored || ( flags.types & filter.types ) == 0 )
		return false;

	return flags.resolve != 0 || ( filter.bDetectors && flags.detect != 0 );
}
} // namespace

void PhysicsWorld::AddBody( RigidBody* body )
{
	GAIA_ASSERT( std::find( m_Bodies.begin(), m_Bodies.end(), body ) == m_Bodies.end() );
	m_Bodies.push_back( body );
}

// Note: The others keep their order, so the same level always steps the same
void PhysicsWorld::RemoveBody( RigidBody* body )
{
	std::erase( m_Bodies, body );
}

void PhysicsWorld::AddCollider( Collider* collider )
{
	GAIA_ASSERT( collider->m_Handle == Collider::kNoHandle );
	if( m_FreeHandles.empty() )
	{
		collider->m_Handle = static_cast<u32>( m_Colliders.size() );
		m_Colliders.push_back( collider );
	}
	else
	{
		collider->m_Handle = m_FreeHandles.back();
		m_FreeHandles.pop_back();
		m_Colliders[collider->m_Handle] = collider;
	}
	UpdateCollider( collider );
}

void PhysicsWorld::RemoveCollider( Collider* collider )
{
	GAIA_ASSERT( collider->m_Handle != Collider::kNoHandle );
	for( const ColliderPair& pair : m_DetectedPairs )
	{
		if( pair.first == collider || pair.second == collider )
		{
			Collider* other = pair.first == collider ? pair.second : pair.first;
			other->OnCollisionEnded( *collider );
		}
	}

	GetTree( collider->m_bMovingTree ).Remove( collider->m_Leaf );
	m_Colliders[collider->m_Handle] = nullptr;
	m_FreeHandles.push_back( collider->m_Handle );
	collider->m_Handle = Collider::kNoHandle;
	collider->m_Leaf   = Collider::kNoHandle;

	auto isColliders = [collider]( const auto& pair ) { return pair.first == collider || pair.second == collider; };
	std::erase_if( m_Pairs, isColliders );
	std::erase_if( m_Contacts, isColliders );
	std::erase_if( m_DetectedPairs, isColliders );
}

std::vector<Collider*> PhysicsWorld::GetColliders() const
{
	std::vector<Collider*> colliders = m_Colliders;
	std::erase( colliders, nullptr );
	return colliders;
}

void PhysicsWorld::UpdateCollider( Collider* collider )
{
	GAIA_ASSERT( collider->m_Handle != Collider::kNoHandle );
	collider->m_Bounds = collider->m_Shape.GetBounds( collider->GetPose() );

	// Note: Its body can change type at any time
	const bool bMoving = collider->m_Body != nullptr && collider->m_Body->GetType() != BodyType::Static;
	if( collider->m_Leaf != Collider::kNoHandle && collider->m_bMovingTree == bMoving )
	{
		const Vec3 nextMove = bMoving ? collider->m_Body->GetLinearVelocity() * Scalar( m_Time.stepTime ) : Vec3::V_Zero;
		GetTree( bMoving ).Move( collider->m_Leaf, collider->m_Bounds, nextMove );
		return;
	}

	if( collider->m_Leaf != Collider::kNoHandle )
	{
		GetTree( collider->m_bMovingTree ).Remove( collider->m_Leaf );
	}
	collider->m_bMovingTree = bMoving;
	collider->m_Leaf        = GetTree( bMoving ).Add( collider->m_Bounds, collider->m_Handle );
}

void PhysicsWorld::SetStepRate( u32 stepsPerSecond )
{
	GAIA_ASSERT( stepsPerSecond > 0 );
	m_Time.stepTime = 1.0f / static_cast<float>( stepsPerSecond );
}

void PhysicsWorld::Update( float deltaTime )
{
	m_Time.Advance( deltaTime );
	for( RigidBody* body : m_Bodies )
	{
		body->GatherForces( deltaTime );
	}

	if( m_Time.HasStep() )
	{
		TakeSteps();
	}

	for( RigidBody* body : m_Bodies )
	{
		body->UpdateInterpolatedPose( m_Time.GetStepFraction() );
	}
}

void PhysicsWorld::TakeSteps()
{
	for( RigidBody* body : m_Bodies )
	{
		body->AverageForces( m_Time.gatheredTime );
	}

	while( m_Time.TakeStep() )
	{
		Step();
	}

	// Note: For the queries made until the next step
	UpdateColliders();

	for( RigidBody* body : m_Bodies )
	{
		body->ClearForces();
	}
}

void PhysicsWorld::Reset()
{
	GAIA_ASSERT( m_Bodies.empty() );
	GAIA_ASSERT( m_FreeHandles.size() == m_Colliders.size() );
	m_Colliders.clear();
	m_FreeHandles.clear();
	m_MovingTree.Clear();
	m_StaticTree.Clear();
	m_Time.Reset();
}

void PhysicsWorld::PhysicsTime::Advance( float deltaTime )
{
	// Note: Bodies slow down in a longer frame, or the steps to catch up would make the next one longer still
	constexpr float kMaxFrameTime = 0.05f;

	pendingTime += Min( deltaTime, kMaxFrameTime );
	gatheredTime += deltaTime;
}

bool PhysicsWorld::PhysicsTime::TakeStep()
{
	if( !HasStep() )
		return false;

	pendingTime -= stepTime;
	gatheredTime = 0.0f;
	return true;
}

void PhysicsWorld::PhysicsTime::Reset()
{
	pendingTime  = 0.0f;
	gatheredTime = 0.0f;
}

void PhysicsWorld::Step()
{
	UpdateColliders();
	FindPairs();
	FindContacts();
	UpdateDetections();
	for( RigidBody* body : m_Bodies )
	{
		body->StartStep();
	}
	m_Solver.Step( m_Bodies, m_Contacts, m_Gravity, m_Time.stepTime );
}

void PhysicsWorld::UpdateColliders()
{
	for( Collider* collider : m_Colliders )
	{
		if( collider != nullptr && collider->m_Body != nullptr )
		{
			UpdateCollider( collider );
		}
	}
}

void PhysicsWorld::FindPairs()
{
	// Note: The trees compare fattened boxes, so the real ones are compared again
	m_Pairs.clear();
	m_DetectCandidates.clear();
	auto addPair = [this]( u32 firstHandle, u32 secondHandle ) {
		// Note: Always in the same order, as a contact's normal and features depend on it
		Collider*               first    = m_Colliders[Min( firstHandle, secondHandle )];
		Collider*               second   = m_Colliders[Max( firstHandle, secondHandle )];
		const CollisionResponse response = first->m_CollisionFlags.GetResponse( second->m_CollisionFlags );
		if( response == CollisionResponse::Ignore || !Intersects( AxisAlignedBox( first->m_Bounds ), AxisAlignedBox( second->m_Bounds ) ) )
			return;

		if( response == CollisionResponse::Detect )
		{
			m_DetectCandidates.push_back( { first, second } );
		}
		else if( HasBodyOfType( *first, BodyType::Dynamic ) || HasBodyOfType( *second, BodyType::Dynamic ) )
		{
			m_Pairs.push_back( { first, second } );
		}
	};
	m_MovingTree.GetPairs( addPair );
	m_MovingTree.GetPairs( m_StaticTree, addPair );
}

void PhysicsWorld::FindContacts()
{
	using PointKey = std::tuple<u32, u32, u64>;
	std::map<PointKey, ContactImpulse> lastImpulses;
	for( const Contact& contact : m_Contacts )
	{
		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			lastImpulses[PointKey( contact.first->m_Handle, contact.second->m_Handle, contact.manifold.points[i].feature )] = contact.impulses[i];
		}
	}

	m_Contacts.clear();
	std::vector<ContactManifold> manifolds;
	for( const ColliderPair& pair : m_Pairs )
	{
		manifolds.clear();
		AddContacts( pair.first->GetShape(), pair.first->GetPose(), pair.second->GetShape(), pair.second->GetPose(), manifolds );
		for( const ContactManifold& manifold : manifolds )
		{
			Contact& contact = m_Contacts.emplace_back( Contact{ pair.first, pair.second, manifold } );
			for( u32 i = 0; i < manifold.pointCount; ++i )
			{
				const auto last = lastImpulses.find( PointKey( pair.first->m_Handle, pair.second->m_Handle, manifold.points[i].feature ) );
				if( last != lastImpulses.end() )
				{
					contact.impulses[i] = last->second;
				}
			}
		}
	}
}

void PhysicsWorld::UpdateDetections()
{
	std::vector<ColliderPair> touching;
	for( const ColliderPair& pair : m_DetectCandidates )
	{
		if( ShapesTouch( pair.first->GetShape(), pair.first->GetPose(), pair.second->GetShape(), pair.second->GetPose() ) )
		{
			touching.push_back( pair );
		}
	}

	// Note: By handle, as the trees give them in their own order
	auto isBefore = []( const ColliderPair& a, const ColliderPair& b ) {
		return std::tie( a.first->m_Handle, a.second->m_Handle ) < std::tie( b.first->m_Handle, b.second->m_Handle );
	};
	std::sort( touching.begin(), touching.end(), isBefore );

	std::vector<ColliderPair> ended;
	std::vector<ColliderPair> started;
	std::set_difference( m_DetectedPairs.begin(), m_DetectedPairs.end(), touching.begin(), touching.end(), std::back_inserter( ended ), isBefore );
	std::set_difference( touching.begin(), touching.end(), m_DetectedPairs.begin(), m_DetectedPairs.end(), std::back_inserter( started ), isBefore );
	m_DetectedPairs = std::move( touching );

	for( const ColliderPair& pair : ended )
	{
		pair.first->OnCollisionEnded( *pair.second );
		pair.second->OnCollisionEnded( *pair.first );
	}
	for( const ColliderPair& pair : started )
	{
		pair.first->OnCollisionStarted( *pair.second );
		pair.second->OnCollisionStarted( *pair.first );
	}
}

bool PhysicsWorld::Raycast( const Ray& ray, float maxDistance, QueryHit& outHit, const QueryFilter& filter ) const
{
	auto testFn = [&ray]( const Collider& collider, float distance, RayHit& outRayHit ) {
		return RaycastShape( ray, distance, collider.GetShape(), collider.GetPose(), outRayHit );
	};
	return FindNearest( ray, Vec3::V_Zero, maxDistance, filter, outHit, testFn );
}

bool PhysicsWorld::ShapeCast( const ColliderShape& shape, const RigidTransform& pose, const Vec3& direction, float maxDistance, QueryHit& outHit, const QueryFilter& filter ) const
{
	auto testFn = [&]( const Collider& collider, float distance, RayHit& outRayHit ) {
		return CastShape( shape, pose, direction, distance, collider.GetShape(), collider.GetPose(), outRayHit );
	};
	const BoundingBox bounds = shape.GetBounds( pose );
	return FindNearest( Ray( bounds.GetCenter(), direction ), bounds.GetSize() * Scalar( 0.5f ), maxDistance, filter, outHit, testFn );
}

template <typename TestFn>
bool PhysicsWorld::FindNearest( const Ray& ray, const Vec3& halfSize, float maxDistance, const QueryFilter& filter, QueryHit& outHit, TestFn&& testFn ) const
{
	auto testItemFn = [&]( u32 handle, float& distance ) {
		Collider* collider = m_Colliders[handle];
		if( !IsFound( *collider, filter ) || !testFn( *collider, distance, outHit ) )
			return false;

		distance        = outHit.distance;
		outHit.collider = collider;
		return true;
	};
	const bool bMoving = m_MovingTree.BoxCast( ray, halfSize, maxDistance, testItemFn );
	return m_StaticTree.BoxCast( ray, halfSize, bMoving ? outHit.distance : maxDistance, testItemFn ) || bMoving;
}

std::vector<Collider*> PhysicsWorld::Overlap( const ColliderShape& shape, const RigidTransform& pose, const QueryFilter& filter ) const
{
	std::vector<Collider*> touching;
	auto                   visitFn = [&]( u32 handle ) {
		Collider* collider = m_Colliders[handle];
		if( IsFound( *collider, filter ) && ShapesTouch( shape, pose, collider->GetShape(), collider->GetPose() ) )
		{
			touching.push_back( collider );
		}
	};
	const AxisAlignedBox bounds( shape.GetBounds( pose ) );
	m_MovingTree.Query( bounds, visitFn );
	m_StaticTree.Query( bounds, visitFn );

	std::sort( touching.begin(), touching.end(), []( const Collider* a, const Collider* b ) { return a->m_Handle < b->m_Handle; } );
	return touching;
}
