#include "physicsWorld.h"

#include <core/log.h>
#include <math/geometry/intersection.h>
#include <math/mathHelpers.h>
#include <physics/collider.h>
#include <physics/contacts/contacts.h>
#include <physics/rigidBody.h>

#include <algorithm>
#include <map>
#include <tuple>

namespace
{
bool HasBodyOfType( const Collider& collider, BodyType type )
{
	return collider.GetBody() != nullptr && collider.GetBody()->GetType() == type;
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
	GetTree( collider->m_bMovingTree ).Remove( collider->m_Leaf );
	m_Colliders[collider->m_Handle] = nullptr;
	m_FreeHandles.push_back( collider->m_Handle );
	collider->m_Handle = Collider::kNoHandle;
	collider->m_Leaf   = Collider::kNoHandle;

	auto isColliders = [collider]( const auto& pair ) { return pair.first == collider || pair.second == collider; };
	std::erase_if( m_Pairs, isColliders );
	std::erase_if( m_Contacts, isColliders );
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
	FindPairs();
	FindContacts();
	for( RigidBody* body : m_Bodies )
	{
		body->StartStep();
	}
	m_Solver.Step( m_Bodies, m_Contacts, m_Gravity, m_Time.stepTime );
}

void PhysicsWorld::FindPairs()
{
	for( Collider* collider : m_Colliders )
	{
		if( collider != nullptr && collider->m_Body != nullptr )
		{
			UpdateCollider( collider );
		}
	}

	// Note: The trees compare fattened boxes, so the real ones are compared again
	m_Pairs.clear();
	auto addPair = [this]( u32 firstHandle, u32 secondHandle ) {
		// Note: Always in the same order, as a contact's normal and features depend on it
		Collider* first  = m_Colliders[Min( firstHandle, secondHandle )];
		Collider* second = m_Colliders[Max( firstHandle, secondHandle )];
		if( !HasBodyOfType( *first, BodyType::Dynamic ) && !HasBodyOfType( *second, BodyType::Dynamic ) )
			return;

		if( first->CanTouch( *second ) && Intersects( AxisAlignedBox( first->m_Bounds ), AxisAlignedBox( second->m_Bounds ) ) )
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
