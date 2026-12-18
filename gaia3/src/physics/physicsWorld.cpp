#include "physicsWorld.h"

#include <core/log.h>
#include <math/geometry/intersection.h>
#include <math/mathHelpers.h>
#include <physics/collider/collider.h>
#include <physics/contacts/contacts.h>
#include <physics/rigidBody.h>

#include <algorithm>
#include <iterator>
#include <map>
#include <tuple>
#include <unordered_map>

namespace
{
bool HasBodyOfType( const Collider& collider, BodyType type )
{
	return collider.GetBody() != nullptr && collider.GetBody()->GetType() == type;
}

// Note: For a collider or one of its pieces
bool IsFound( const Collider& collider, const QueryFilter& filter )
{
	const CollisionFlags& flags = collider.GetCollisionFlags();
	if( &collider == filter.ignored || ( flags.types & filter.types ) == 0 )
		return false;

	return flags.resolve != 0 || ( filter.bDetectors && flags.detect != 0 );
}

void SendCollisionStarted( const Collider& collider, Collider& other )
{
	if( collider.GetListener() != nullptr )
	{
		collider.GetListener()->OnCollisionStarted( other );
	}
}

void SendCollisionEnded( const Collider& collider, Collider& other )
{
	if( collider.GetListener() != nullptr )
	{
		collider.GetListener()->OnCollisionEnded( other );
	}
}
// Note: Two colliders this near already have a contact, also as far as they can move toward each other in a step
float GetContactMargin( const Collider& first, const Collider& second )
{
	return ContactManifold::kMargin + first.GetReach() + second.GetReach();
}

// Note: Those whose pieces respond to each other in one way
ContactFilterFn MakeResponseFilter( CollisionResponse response )
{
	return [response]( const Collider& first, const Collider& second ) { return first.GetCollisionFlags().GetResponse( second.GetCollisionFlags() ) == response; };
}

bool HasPieces( const Collider& first, const Collider& second, const ContactFilterFn& filterFn )
{
	for( u32 i = 0; i < first.GetPieceCount(); ++i )
	{
		for( u32 j = 0; j < second.GetPieceCount(); ++j )
		{
			if( filterFn( first.GetPiece( i ), second.GetPiece( j ) ) )
				return true;
		}
	}
	return false;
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
	GAIA_ASSERT( collider->m_Handle != Collider::kNoHandle );
	collider->PlacePieces();
	collider->m_Bounds = collider->GetBounds();

	// Note: Its body can change type at any time
	const bool bMoving = collider->m_Body != nullptr && collider->m_Body->GetType() != BodyType::Static;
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
}

void PhysicsWorld::TakeSteps()
{
	for( RigidBody* body : m_Bodies )
	{
		body->StartSimulating();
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
	m_Pairs.clear();
	m_DetectCandidates.clear();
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

		// Note: Compounds can do both, when some of their pieces push and others only detect
		if( HasPieces( *first, *second, detectsFn ) )
		{
			m_DetectCandidates.push_back( { first, second } );
		}
		if( HasPieces( *first, *second, resolvesFn ) && ( HasBodyOfType( *first, BodyType::Dynamic ) || HasBodyOfType( *second, BodyType::Dynamic ) ) )
		{
			m_Pairs.push_back( { first, second } );
		}
	}
}

void PhysicsWorld::FindContacts()
{
	auto getPairKey = []( const Collider& first, const Collider& second ) { return static_cast<u64>( first.m_Handle ) << 32 | second.m_Handle; };

	using PointKey = std::tuple<u32, u32, ContactFeature>;
	std::map<PointKey, ContactImpulse> lastImpulses;
	std::unordered_map<u64, float>     lastPushes;
	for( const Contact& contact : m_Contacts )
	{
		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			lastImpulses[PointKey( contact.first->m_Handle, contact.second->m_Handle, contact.manifold.points[i].feature )] = contact.impulses[i];
			lastPushes[getPairKey( *contact.first, *contact.second )] += contact.impulses[i].normal;
		}
	}

	m_Contacts.clear();
	const ContactFilterFn        resolvesFn = MakeResponseFilter( CollisionResponse::Resolve );
	std::vector<ContactManifold> manifolds;
	for( const ColliderPair& pair : m_Pairs )
	{
		manifolds.clear();
		AddContacts( *pair.first, *pair.second, manifolds, GetContactMargin( *pair.first, *pair.second ), resolvesFn );
		const u64        firstContact = m_Contacts.size();
		float            pushLeft     = 0.0f;
		std::vector<u32> newPoints;
		const auto       lastPush = lastPushes.find( getPairKey( *pair.first, *pair.second ) );
		if( lastPush != lastPushes.end() )
		{
			pushLeft = lastPush->second;
		}
		for( const ContactManifold& manifold : manifolds )
		{
			Contact& contact = m_Contacts.emplace_back( Contact{ pair.first, pair.second, manifold } );
			for( u32 i = 0; i < manifold.pointCount; ++i )
			{
				const auto last = lastImpulses.find( PointKey( pair.first->m_Handle, pair.second->m_Handle, manifold.points[i].feature ) );
				if( last != lastImpulses.end() )
				{
					contact.impulses[i] = last->second;
					pushLeft -= last->second.normal;
				}
				else if( manifold.points[i].depth >= 0.0f )
				{
					newPoints.push_back( static_cast<u32>( ( m_Contacts.size() - 1 - firstContact ) * ContactManifold::kMaxPoints + i ) );
				}
			}
		}

		// Note: Parts that are new, as a round edge gives other corners while it turns, share what the ones gone pushed with
		for( const u32 point : newPoints )
		{
			m_Contacts[firstContact + point / ContactManifold::kMaxPoints].impulses[point % ContactManifold::kMaxPoints].normal = Max( pushLeft, 0.0f ) / static_cast<float>( newPoints.size() );
		}
	}
}

void PhysicsWorld::UpdateDetections()
{
	const ContactFilterFn     detectsFn = MakeResponseFilter( CollisionResponse::Detect );
	std::vector<ColliderPair> touching;
	for( const ColliderPair& pair : m_DetectCandidates )
	{
		if( AreTouching( *pair.first, *pair.second, detectsFn ) )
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
		for( u32 i = 0; i < collider->GetPieceCount(); ++i )
		{
			const Collider& piece = collider->GetPiece( i );
			RayHit          hit;
			if( IsFound( piece, filter ) && piece.Raycast( ray, distance, hit ) )
			{
				bHit     = true;
				distance = hit.distance;
				outHit   = QueryHit{ hit, collider, collider->GetType() == ColliderType::Compound ? i : QueryHit::kNoPiece };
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
