#include "physicsWorld.h"

#include <core/containers.h>
#include <core/log.h>
#include <math/geometry/intersection.h>
#include <math/mathHelpers.h>
#include <physics/collider/collider.h>
#include <physics/contacts/contacts.h>
#include <physics/physicsActor.h>
#include <physics/physicsEntity.h>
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
	return collider.GetBody()->GetType() == type;
}

// Note: For a collider or one of its shapes
bool IsFound( const Collider& collider, const QueryFilter& filter )
{
	const CollisionFlags& flags = collider.GetCollisionFlags();
	if( &collider == filter.ignored || ( flags.types & filter.types ) == 0 )
		return false;

	return flags.resolve != 0 || ( filter.bDetectors && flags.detect != 0 );
}

// Note: Null when there is nobody to tell. Bodies of the same actor can touch each other, and that isn't a collision
PhysicsEntity* GetEntityToTell( const Collider& collider, const Collider& other )
{
	return collider.GetActor() != other.GetActor() ? collider.GetActor()->GetEntity() : nullptr;
}

void SendCollisionStarted( const Collider& collider, const Collider& other )
{
	PhysicsEntity* entity = GetEntityToTell( collider, other );
	if( entity != nullptr )
	{
		entity->OnCollisionStarted( collider.GetBodyIndex(), *other.GetActor(), other.GetBodyIndex() );
	}
}

void SendCollisionEnded( const Collider& collider, const Collider& other )
{
	PhysicsEntity* entity = GetEntityToTell( collider, other );
	if( entity != nullptr )
	{
		entity->OnCollisionEnded( collider.GetBodyIndex(), *other.GetActor(), other.GetBodyIndex() );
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

PhysicsWorld::PhysicsWorld()  = default;
PhysicsWorld::~PhysicsWorld() = default;

PhysicsActor* PhysicsWorld::CreateActor()
{
	m_Actors.push_back( unique<PhysicsActor>( new PhysicsActor( *this ) ) );
	return m_Actors.back().get();
}

// Note: The others keep their order, so the same level always steps the same
void PhysicsWorld::DestroyActor( PhysicsActor* actor )
{
	actor->LeaveWorld();
	std::erase_if( m_Actors, [actor]( const unique<PhysicsActor>& other ) { return other.get() == actor; } );
}

std::vector<RigidBody*> PhysicsWorld::GetBodies() const
{
	std::vector<RigidBody*> bodies;
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		for( u32 i = 0; i < actor->GetBodyCount(); ++i )
		{
			bodies.push_back( &actor->GetBody( i ) );
		}
	}
	return bodies;
}

std::vector<Joint*> PhysicsWorld::GetJoints() const
{
	std::vector<Joint*> joints;
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		for( u32 i = 0; i < actor->GetJointCount(); ++i )
		{
			joints.push_back( &actor->GetJoint( i ) );
		}
		for( const ActorChild& child : actor->GetChildren() )
		{
			joints.push_back( child.joint.get() );
		}
	}
	return joints;
}

void PhysicsWorld::RemoveBody( RigidBody& body )
{
	WakeTouching( body );
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		actor->RemoveJointsOf( body );
	}
	for( Island& island : m_Islands )
	{
		std::erase( island.bodies, &body );
	}
	std::erase_if( m_Islands, []( const Island& island ) { return island.bodies.empty(); } );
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
	UpdateColliderPoseAndWake( collider );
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

void PhysicsWorld::UpdateColliderPoseAndWake( Collider* collider )
{
	// Note: Those near where it was and where it is
	WakeTouching( collider );
	UpdateColliderPoseFromBody( collider );
	WakeAround( *collider );
}

void PhysicsWorld::WakeAround( const Collider& collider )
{
	// Note: Its body wakes the others with it
	RigidBody* body = collider.GetBody();
	if( body->GetType() != BodyType::Static )
	{
		body->WakeUp();
		return;
	}

	WakeTouching( &collider );
	if( collider.IsEmpty() )
		return;

	// Note: Those asleep are all in the static tree
	for( const u32 handle : GetStaticTree().Query( AxisAlignedBox( collider.GetBounds().Grown( ContactManifold::kMargin ) ) ) )
	{
		m_Colliders[handle]->GetBody()->WakeUp();
	}
}

void PhysicsWorld::WakeTouching( const Collider* collider )
{
	for( const Contact& contact : m_Contacts )
	{
		if( contact.first == collider || contact.second == collider )
		{
			contact.first->GetBody()->WakeUp();
			contact.second->GetBody()->WakeUp();
		}
	}
	for( const ColliderPair& pair : m_DetectedPairs )
	{
		if( pair.first == collider || pair.second == collider )
		{
			pair.first->GetBody()->WakeUp();
			pair.second->GetBody()->WakeUp();
		}
	}
}

void PhysicsWorld::WakeTouching( const RigidBody& body )
{
	for( const Contact& contact : m_Contacts )
	{
		if( contact.first->GetBody() == &body || contact.second->GetBody() == &body )
		{
			WakeTouching( contact.first );
		}
	}
}

void PhysicsWorld::WakeAll()
{
	for( RigidBody* body : GetBodies() )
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

void PhysicsWorld::SetGravity( const Vec3& gravity )
{
	if( gravity != m_Gravity )
	{
		m_Gravity = gravity;
		WakeAll();
	}
}

void PhysicsWorld::UpdateColliderPoseFromBody( Collider* collider )
{
	GAIA_ASSERT( collider->m_Handle != Collider::kNoHandle );
	collider->UpdateShapePosesFromCollider();
	collider->m_Bounds = collider->GetBounds();

	// Note: Its body can change type or sleep at any time
	const bool bMoving       = collider->m_Body->GetType() != BodyType::Static && !collider->m_Body->IsAsleep();
	collider->m_LastBodyPose = collider->m_Body->GetPose();
	collider->m_Reach        = 0.0f;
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
	const std::vector<RigidBody*> bodies = GetBodies();
	m_Time.Advance( deltaTime );
	for( RigidBody* body : bodies )
	{
		body->GatherForces( deltaTime );
	}

	if( m_Time.HasStep() )
	{
		TakeSteps( bodies );
	}

	// Note: First all of them, so an entity that looks at another actor finds it in its place
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		actor->InterpolateBodyPoses( m_Time.GetStepFraction() );
	}
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		actor->UpdateEntityPoseFromBody();
		actor->UpdateSkeletonPose();
	}
}

void PhysicsWorld::TakeSteps( const std::vector<RigidBody*>& bodies )
{
	const auto              start = std::chrono::steady_clock::now();
	std::vector<RigidBody*> moving;
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		actor->StartSimulating();
	}
	for( RigidBody* body : bodies )
	{
		body->AverageForces( m_Time.gatheredTime );

		// Note: Also a Static one, which could have been moving until now
		body->StartStep();
		if( body->GetType() != BodyType::Static )
		{
			moving.push_back( body );
		}
	}

	u32 steps = 0;
	while( m_Time.TakeStep() )
	{
		Step( moving );
		++steps;
	}

	// Note: For the queries made until the next step
	UpdateColliderPosesFromBodies();

	for( RigidBody* body : bodies )
	{
		body->ClearForces();
	}
	m_Editor_StepCost = std::chrono::duration<float, std::milli>( std::chrono::steady_clock::now() - start ).count() / static_cast<float>( steps );
}

void PhysicsWorld::Reset()
{
	GAIA_ASSERT( m_Actors.empty() );
	m_Colliders.clear();
	m_FreeHandles.clear();
	m_MovingTree.Clear();
	m_StaticTree.Clear();
	m_Time.Reset();
}

u64 PhysicsWorld::Editor_GetAsleepCount() const
{
	u64 count = 0;
	for( const RigidBody* body : GetBodies() )
	{
		count += body->IsAsleep() ? 1 : 0;
	}
	return count;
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

void PhysicsWorld::Step( const std::vector<RigidBody*>& bodies )
{
	// Note: Also before finding what they touch now, or one that lost what was under it could stay asleep
	FindIslands( bodies );
	UpdateColliderPosesFromBodies();
	FindPairs();
	FindContacts();
	UpdateDetections();
	FindIslands( bodies );
	if( m_bCanSleep )
	{
		SleepAtRest( bodies );
	}
	for( RigidBody* body : bodies )
	{
		body->StartStep();
	}
	m_Solver.Step( bodies, GetJoints(), m_Contacts, m_Gravity, m_Time.stepTime );
	for( RigidBody* body : bodies )
	{
		body->UpdateStillTime( m_Time.stepTime );
	}
}

void PhysicsWorld::UpdateColliderPosesFromBodies()
{
	for( Collider* collider : m_Colliders )
	{
		if( collider == nullptr )
			continue;

		// Note: One that has just stopped still has to go to the static tree, and a Static one can be moved by its body
		const RigidBody& body     = *collider->m_Body;
		const bool       bCanMove = body.GetType() != BodyType::Static && !body.IsAsleep();
		if( bCanMove || collider->m_bMovingTree || collider->m_LastBodyPose != body.GetPose() )
		{
			UpdateColliderPoseFromBody( collider );
		}
	}
}

std::set<std::pair<const RigidBody*, const RigidBody*>> PhysicsWorld::GetIgnoredPairs() const
{
	std::set<std::pair<const RigidBody*, const RigidBody*>> ignored;
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		for( const auto& [first, second] : actor->m_IgnoredPairs )
		{
			ignored.insert( { first, second } );
			ignored.insert( { second, first } );
		}
	}
	for( const Joint* joint : GetJoints() )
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
	std::vector<std::pair<u32, u32>>       nearPairs   = GetMovingTree().GetPairs();
	const std::vector<std::pair<u32, u32>> staticPairs = GetMovingTree().GetPairs( GetStaticTree() );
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

		const bool bIgnored = ignored.contains( { first->GetBody(), second->GetBody() } );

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

void PhysicsWorld::FindIslands( const std::vector<RigidBody*>& bodies )
{
	IslandFinder finder( bodies );
	for( const Contact& contact : m_Contacts )
	{
		finder.Join( contact.first->GetBody(), contact.second->GetBody() );
	}
	for( const Joint* joint : GetJoints() )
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

void PhysicsWorld::SleepAtRest( const std::vector<RigidBody*>& bodies )
{
	for( RigidBody* body : bodies )
	{
		if( body->IsAtRest() )
		{
			body->FallAsleep();
		}
	}
}

bool PhysicsWorld::AreAsleep( const Collider& first, const Collider& second )
{
	const bool bAnyAsleep = first.m_Body->IsAsleep() || second.m_Body->IsAsleep();
	return bAnyAsleep && !first.m_bMovingTree && !second.m_bMovingTree;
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
				outHit   = QueryHit{ hit, collider, i };
			}
		}
		return bHit;
	};
	const bool bMoving = GetMovingTree().Raycast( ray, maxDistance, testColliderFn );
	return GetStaticTree().Raycast( ray, bMoving ? outHit.distance : maxDistance, testColliderFn ) || bMoving;
}

std::vector<Collider*> PhysicsWorld::Overlap( const Collider& collider, const QueryFilter& filter ) const
{
	const AxisAlignedBox   bounds( collider.GetBounds() );
	std::vector<u32>       handles       = GetMovingTree().Query( bounds );
	const std::vector<u32> staticHandles = GetStaticTree().Query( bounds );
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
