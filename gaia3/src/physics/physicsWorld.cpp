#include "physicsWorld.h"

#include <core/containers.h>
#include <core/log.h>
#include <math/geometry/intersection.h>
#include <math/mathHelpers.h>
#include <physics/collider/collider.h>
#include <physics/contacts/contacts.h>
#include <physics/joints/joint.h>
#include <physics/rigidBody.h>
#include <physics/solver/lastImpulses.h>

#include <algorithm>
#include <chrono>
#include <set>
#include <utility>

namespace
{
bool HasBodyOfType( const Collider& collider, BodyType type )
{
	return collider.GetBody() != nullptr && collider.GetBody()->GetType() == type;
}

// Note: For a collider or one of its shapes
bool IsFound( const Collider& collider, const QueryFilter& filter )
{
	const CollisionFlags& flags = collider.GetCollisionFlags();
	if( &collider == filter.ignored || ( flags.types & filter.types ) == 0 )
		return false;

	return flags.resolve != 0 || ( filter.bDetectors && flags.detect != 0 );
}

void WakeBody( const Collider& collider )
{
	if( collider.GetBody() != nullptr )
	{
		collider.GetBody()->WakeUp();
	}
}

void SendCollisionStarted( Collider& collider, Collider& other )
{
	if( collider.GetListener() != nullptr )
	{
		collider.GetListener()->OnCollisionStarted( collider, other );
	}
}

void SendCollisionEnded( Collider& collider, Collider& other )
{
	if( collider.GetListener() != nullptr )
	{
		collider.GetListener()->OnCollisionEnded( collider, other );
	}
}

// Note: Two colliders this near already have a contact, also as far as they can move toward each other in a step
float GetContactMargin( const Collider& first, const Collider& second )
{
	return ContactManifold::kMargin + first.GetReach() + second.GetReach();
}

// Note: Those whose shapes respond to each other in one way
ContactFilterFn MakeResponseFilter( CollisionResponse response )
{
	return [response]( const Collider& first, const Collider& second ) { return first.GetCollisionFlags().GetResponse( second.GetCollisionFlags() ) == response; };
}

bool HasShapes( const Collider& first, const Collider& second, const ContactFilterFn& filterFn )
{
	for( u32 i = 0; i < first.GetShapeCount(); ++i )
	{
		for( u32 j = 0; j < second.GetShapeCount(); ++j )
		{
			if( filterFn( first.GetShape( i ), second.GetShape( j ) ) )
				return true;
		}
	}
	return false;
}
} // namespace

void PhysicsWorld::AddBody( RigidBody* body )
{
	GAIA_ASSERT( !Contains( m_Bodies, body ) );
	m_Bodies.push_back( body );
}

// Note: The others keep their order, so the same level always steps the same
void PhysicsWorld::RemoveBody( RigidBody* body )
{
	WakeTouching( body );
	for( u64 i = m_Joints.size(); i > 0; --i )
	{
		Joint* joint = m_Joints[i - 1];
		if( joint->GetFirst() == body || joint->GetSecond() == body )
		{
			RemoveJoint( joint );
		}
	}
	std::erase_if( m_IgnoredPairs, [body]( const auto& pair ) { return pair.first == body || pair.second == body; } );
	std::erase( m_Bodies, body );
	for( Island& island : m_Islands )
	{
		std::erase( island.bodies, body );
	}
	std::erase_if( m_Islands, []( const Island& island ) { return island.bodies.empty(); } );
}

void PhysicsWorld::IgnorePair( RigidBody* first, RigidBody* second )
{
	first->WakeUp();
	second->WakeUp();
	m_IgnoredPairs.push_back( { first, second } );
}

void PhysicsWorld::AddJoint( Joint* joint )
{
	GAIA_ASSERT( !joint->m_bInWorld );
	GAIA_ASSERT( joint->GetFirst() == nullptr || Contains( m_Bodies, joint->GetFirst() ) );
	GAIA_ASSERT( joint->GetSecond() == nullptr || Contains( m_Bodies, joint->GetSecond() ) );
	joint->m_bInWorld = true;
	joint->WakeBodies();
	m_Joints.push_back( joint );
}

void PhysicsWorld::RemoveJoint( Joint* joint )
{
	GAIA_ASSERT( joint->m_bInWorld );
	joint->m_bInWorld = false;
	joint->WakeBodies();
	std::erase( m_Joints, joint );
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
	WakeTouching( collider );
	for( const ColliderPair& pair : m_DetectedPairs )
	{
		if( pair.first == collider || pair.second == collider )
		{
			Collider* other = pair.first == collider ? pair.second : pair.first;
			SendCollisionEnded( *other, *collider );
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
	// Note: Those near where it was and where it is
	WakeTouching( collider );
	PlaceCollider( collider );
	WakeAround( *collider );
}

void PhysicsWorld::WakeAround( const Collider& collider )
{
	// Note: Its body wakes the others with it
	RigidBody* body = collider.GetBody();
	if( body != nullptr && body->GetType() != BodyType::Static )
	{
		body->WakeUp();
		return;
	}

	WakeTouching( &collider );
	if( collider.IsEmpty() )
		return;

	// Note: Those asleep are all in the static tree
	for( const u32 handle : m_StaticTree.Query( AxisAlignedBox( collider.GetBounds().Grown( ContactManifold::kMargin ) ) ) )
	{
		WakeBody( *m_Colliders[handle] );
	}
}

void PhysicsWorld::WakeTouching( const Collider* collider )
{
	for( const Contact& contact : m_Contacts )
	{
		if( contact.first == collider || contact.second == collider )
		{
			WakeBody( *contact.first );
			WakeBody( *contact.second );
		}
	}
	for( const ColliderPair& pair : m_DetectedPairs )
	{
		if( pair.first == collider || pair.second == collider )
		{
			WakeBody( *pair.first );
			WakeBody( *pair.second );
		}
	}
}

void PhysicsWorld::WakeTouching( const RigidBody* body )
{
	for( const Contact& contact : m_Contacts )
	{
		if( contact.first->GetBody() == body || contact.second->GetBody() == body )
		{
			WakeTouching( contact.first );
		}
	}
}

void PhysicsWorld::WakeAll()
{
	for( RigidBody* body : m_Bodies )
	{
		body->WakeUp();
	}
}

void PhysicsWorld::SetCanSleep( bool bCanSleep )
{
	if( bCanSleep != m_bCanSleep )
	{
		m_bCanSleep = bCanSleep;
		WakeAll();
	}
}

u64 PhysicsWorld::GetAsleepCount() const
{
	u64 count = 0;
	for( const RigidBody* body : m_Bodies )
	{
		count += body->IsAsleep() ? 1 : 0;
	}
	return count;
}

void PhysicsWorld::SetGravity( const Vec3& gravity )
{
	if( gravity != m_Gravity )
	{
		m_Gravity = gravity;
		WakeAll();
	}
}

void PhysicsWorld::PlaceCollider( Collider* collider )
{
	GAIA_ASSERT( collider->m_Handle != Collider::kNoHandle );
	collider->PlaceShapes();
	collider->m_Bounds = collider->GetBounds();

	// Note: Its body can change type or sleep at any time
	const bool bMoving = collider->m_Body != nullptr && collider->m_Body->GetType() != BodyType::Static && !collider->m_Body->IsAsleep();
	collider->m_Reach  = 0.0f;
	if( bMoving )
	{
		const RigidBody& body  = *collider->m_Body;
		const float      speed = body.GetLinearVelocity().Length() + m_Gravity.Length() * m_Time.stepTime + body.GetAngularVelocity().Length() * collider->m_Bounds.GetSize().Length() * 0.5f;
		collider->m_Reach      = speed * m_Time.stepTime;
	}

	// Note: So two leaves overlap wherever the colliders are near enough for a contact
	const BoundingBox near = collider->m_Bounds.Grown( collider->m_Reach + ContactManifold::kMargin * 0.5f );
	if( collider->m_Leaf != Collider::kNoHandle && collider->m_bMovingTree == bMoving )
	{
		const Vec3 nextMove = bMoving ? collider->m_Body->GetLinearVelocity() * Scalar( m_Time.stepTime ) : Vec3::V_Zero;
		GetTree( bMoving ).Move( collider->m_Leaf, near, nextMove );
		return;
	}

	if( collider->m_Leaf != Collider::kNoHandle )
	{
		GetTree( collider->m_bMovingTree ).Remove( collider->m_Leaf );
	}
	collider->m_bMovingTree = bMoving;
	collider->m_Leaf        = GetTree( bMoving ).Add( near, collider->m_Handle );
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
	for( RigidBody* body : m_Bodies )
	{
		body->OnWorldUpdated();
	}
}

void PhysicsWorld::TakeSteps()
{
	const auto start = std::chrono::steady_clock::now();
	for( RigidBody* body : m_Bodies )
	{
		body->StartSimulating();
		body->AverageForces( m_Time.gatheredTime );
	}

	u32 steps = 0;
	while( m_Time.TakeStep() )
	{
		Step();
		++steps;
	}

	// Note: For the queries made until the next step
	UpdateColliders();

	for( RigidBody* body : m_Bodies )
	{
		body->ClearForces();
	}
	m_StepCost = std::chrono::duration<float, std::milli>( std::chrono::steady_clock::now() - start ).count() / static_cast<float>( steps );
}

void PhysicsWorld::Reset()
{
	GAIA_ASSERT( m_Bodies.empty() );
	GAIA_ASSERT( m_Joints.empty() );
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
	// Note: Also before finding what they touch now, or one that lost what was under it could stay asleep
	FindIslands();
	UpdateColliders();
	FindPairs();
	FindContacts();
	UpdateDetections();
	FindIslands();
	if( m_bCanSleep )
	{
		SleepAtRest();
	}
	for( RigidBody* body : m_Bodies )
	{
		body->StartStep();
	}
	m_Solver.Step( m_Bodies, m_Joints, m_Contacts, m_Gravity, m_Time.stepTime );
	for( RigidBody* body : m_Bodies )
	{
		body->UpdateStillTime( m_Time.stepTime );
	}
}

void PhysicsWorld::UpdateColliders()
{
	for( Collider* collider : m_Colliders )
	{
		if( collider == nullptr || collider->m_Body == nullptr )
			continue;

		// Note: One that has just fallen asleep still has to go to the static tree
		if( !collider->m_Body->IsAsleep() || collider->m_bMovingTree )
		{
			PlaceCollider( collider );
		}
	}
}

std::set<std::pair<const RigidBody*, const RigidBody*>> PhysicsWorld::GetIgnoredPairs() const
{
	std::set<std::pair<const RigidBody*, const RigidBody*>> ignored;
	for( const auto& [first, second] : m_IgnoredPairs )
	{
		ignored.insert( { first, second } );
		ignored.insert( { second, first } );
	}
	for( const Joint* joint : m_Joints )
	{
		if( !joint->DoBodiesCollide() )
		{
			ignored.insert( { joint->GetFirst(), joint->GetSecond() } );
			ignored.insert( { joint->GetSecond(), joint->GetFirst() } );
		}
	}
	return ignored;
}

void PhysicsWorld::FindPairs()
{
	const std::set<std::pair<const RigidBody*, const RigidBody*>> ignored = GetIgnoredPairs();
	m_DetectCandidates.clear();

	// Note: Those asleep stay as they are, as the trees don't pair them
	std::erase_if( m_Pairs, []( const ColliderPair& pair ) { return !AreAsleep( *pair.first, *pair.second ); } );
	std::vector<std::pair<u32, u32>>       nearPairs   = m_MovingTree.GetPairs();
	const std::vector<std::pair<u32, u32>> staticPairs = m_MovingTree.GetPairs( m_StaticTree );
	nearPairs.insert( nearPairs.end(), staticPairs.begin(), staticPairs.end() );
	const ContactFilterFn detectsFn  = MakeResponseFilter( CollisionResponse::Detect );
	const ContactFilterFn resolvesFn = MakeResponseFilter( CollisionResponse::Resolve );
	for( const auto& [firstHandle, secondHandle] : nearPairs )
	{
		// Note: Always in the same order, as a contact's normal and features depend on it
		Collider* first  = m_Colliders[Min( firstHandle, secondHandle )];
		Collider* second = m_Colliders[Max( firstHandle, secondHandle )];

		// Note: The trees compare fattened boxes, so the real ones are compared again
		const CollisionResponse response = first->m_CollisionFlags.GetResponse( second->m_CollisionFlags );
		if( response == CollisionResponse::Ignore || !Intersects( AxisAlignedBox( first->m_Bounds.Grown( GetContactMargin( *first, *second ) ) ), AxisAlignedBox( second->m_Bounds ) ) )
			continue;

		const bool bIgnored = first->GetBody() != nullptr && second->GetBody() != nullptr && ignored.contains( { first->GetBody(), second->GetBody() } );

		// Note: Compounds can do both, when some of their shapes push and others only detect
		if( HasShapes( *first, *second, detectsFn ) )
		{
			m_DetectCandidates.push_back( { first, second } );
		}
		if( !bIgnored && HasShapes( *first, *second, resolvesFn ) && ( HasBodyOfType( *first, BodyType::Dynamic ) || HasBodyOfType( *second, BodyType::Dynamic ) ) )
		{
			m_Pairs.push_back( { first, second } );
		}
	}
}

void PhysicsWorld::FindContacts()
{
	// Note: Those between two asleep go first and stay as they are, so when they wake they go on from what they pushed with
	const auto                 firstAwake = std::stable_partition( m_Contacts.begin(), m_Contacts.end(), []( const Contact& contact ) { return AreAsleep( *contact.first, *contact.second ); } );
	const std::vector<Contact> lastContacts( firstAwake, m_Contacts.end() );
	const LastImpulses         lastImpulses( lastContacts );
	m_Contacts.erase( firstAwake, m_Contacts.end() );

	const ContactFilterFn        resolvesFn = MakeResponseFilter( CollisionResponse::Resolve );
	std::vector<ContactManifold> manifolds;
	for( const ColliderPair& pair : m_Pairs )
	{
		if( AreAsleep( *pair.first, *pair.second ) )
			continue;

		manifolds.clear();
		AddContacts( *pair.first, *pair.second, manifolds, GetContactMargin( *pair.first, *pair.second ), resolvesFn );

		const u64 firstContact = m_Contacts.size();
		for( const ContactManifold& manifold : manifolds )
		{
			m_Contacts.push_back( Contact{ pair.first, pair.second, manifold } );
		}
		lastImpulses.Restore( m_Contacts, firstContact );
	}
}

void PhysicsWorld::FindIslands()
{
	IslandFinder finder( m_Bodies );
	for( const Contact& contact : m_Contacts )
	{
		finder.Join( contact.first->GetBody(), contact.second->GetBody() );
	}
	for( const Joint* joint : m_Joints )
	{
		finder.Join( joint->GetFirst(), joint->GetSecond() );
	}
	m_Islands = finder.GetIslands();
	for( const Island& island : m_Islands )
	{
		for( RigidBody* body : island.bodies )
		{
			body->m_StillTime = island.stillTime;
			body->m_bAsleep   = body->m_bAsleep && body->IsAtRest();
		}
	}
}

void PhysicsWorld::SleepAtRest()
{
	for( RigidBody* body : m_Bodies )
	{
		if( body->GetType() != BodyType::Static && body->IsAtRest() )
		{
			body->FallAsleep();
		}
	}
}

bool PhysicsWorld::AreAsleep( const Collider& first, const Collider& second )
{
	const bool bAnyBody = ( first.m_Body != nullptr && first.m_Body->IsAsleep() ) || ( second.m_Body != nullptr && second.m_Body->IsAsleep() );
	return bAnyBody && !first.m_bMovingTree && !second.m_bMovingTree;
}

void PhysicsWorld::UpdateDetections()
{
	const ContactFilterFn     detectsFn = MakeResponseFilter( CollisionResponse::Detect );
	std::vector<ColliderPair> touching;
	for( const ColliderPair& pair : m_DetectedPairs )
	{
		if( AreAsleep( *pair.first, *pair.second ) )
		{
			touching.push_back( pair );
		}
	}
	for( const ColliderPair& pair : m_DetectCandidates )
	{
		if( AreTouching( *pair.first, *pair.second, detectsFn ) )
		{
			touching.push_back( pair );
		}
	}

	// Note: By handle, as the trees give them in their own order
	auto isBefore = []( const ColliderPair& a, const ColliderPair& b ) {
		if( a.first->m_Handle != b.first->m_Handle )
			return a.first->m_Handle < b.first->m_Handle;

		return a.second->m_Handle < b.second->m_Handle;
	};
	std::sort( touching.begin(), touching.end(), isBefore );

	std::vector<ColliderPair> ended;
	std::vector<ColliderPair> started;
	for( const ColliderPair& pair : m_DetectedPairs )
	{
		if( !std::binary_search( touching.begin(), touching.end(), pair, isBefore ) )
		{
			ended.push_back( pair );
		}
	}
	for( const ColliderPair& pair : touching )
	{
		if( !std::binary_search( m_DetectedPairs.begin(), m_DetectedPairs.end(), pair, isBefore ) )
		{
			started.push_back( pair );
		}
	}
	m_DetectedPairs = std::move( touching );

	for( const ColliderPair& pair : ended )
	{
		SendCollisionEnded( *pair.first, *pair.second );
		SendCollisionEnded( *pair.second, *pair.first );
	}
	for( const ColliderPair& pair : started )
	{
		SendCollisionStarted( *pair.first, *pair.second );
		SendCollisionStarted( *pair.second, *pair.first );
	}
}

bool PhysicsWorld::Raycast( const Ray& ray, float maxDistance, QueryHit& outHit, const QueryFilter& filter ) const
{
	auto testColliderFn = [&]( u32 handle, float& distance ) {
		Collider* collider = m_Colliders[handle];
		if( !IsFound( *collider, filter ) )
			return false;

		bool bHit = false;
		for( u32 i = 0; i < collider->GetShapeCount(); ++i )
		{
			const Collider& shape = collider->GetShape( i );
			RayHit          hit;
			if( IsFound( shape, filter ) && shape.Raycast( ray, distance, hit ) )
			{
				bHit     = true;
				distance = hit.distance;
				outHit   = QueryHit{ hit, collider, collider->GetType() == ColliderType::Compound ? i : QueryHit::kNoShape };
			}
		}
		return bHit;
	};
	const bool bMoving = m_MovingTree.Raycast( ray, maxDistance, testColliderFn );
	return m_StaticTree.Raycast( ray, bMoving ? outHit.distance : maxDistance, testColliderFn ) || bMoving;
}

std::vector<Collider*> PhysicsWorld::Overlap( const Collider& collider, const QueryFilter& filter ) const
{
	const AxisAlignedBox   bounds( collider.GetBounds() );
	std::vector<u32>       handles       = m_MovingTree.Query( bounds );
	const std::vector<u32> staticHandles = m_StaticTree.Query( bounds );
	handles.insert( handles.end(), staticHandles.begin(), staticHandles.end() );

	const ContactFilterFn  isFoundFn = [&filter]( const Collider& first, const Collider& second ) { return IsFound( second, filter ); };
	std::vector<Collider*> touching;
	for( const u32 handle : handles )
	{
		Collider* other = m_Colliders[handle];
		if( IsFound( *other, filter ) && AreTouching( collider, *other, isFoundFn ) )
		{
			touching.push_back( other );
		}
	}

	std::sort( touching.begin(), touching.end(), []( const Collider* a, const Collider* b ) { return a->m_Handle < b->m_Handle; } );
	return touching;
}
