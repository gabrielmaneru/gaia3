#include "testAsserts.h"

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/contacts/contactManifold.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <random>
#include <utility>
#include <vector>

namespace
{
using PairList = std::vector<std::pair<const Collider*, const Collider*>>;

struct TestObject
{
	RigidBody        body;
	unique<Collider> collider;
	bool             bAdded = false;
};

class BroadPhaseTests : public testing::Test
{
protected:
	void SetUp() override { m_World.SetGravity( Vec3::V_Zero ); }

	TestObject& Add( const Vec3& position, bool bBody = true, unique<Collider> collider = new_unique<SphereCollider>( 0.5f ) )
	{
		m_Objects.push_back( std::make_unique<TestObject>() );
		TestObject& object = *m_Objects.back();
		object.collider    = std::move( collider );
		if( bBody )
		{
			object.body.Place( RigidTransform( position, Quat::V_Identity ) );
			object.collider->SetBody( &object.body );
		}
		object.collider->SetPose( RigidTransform( position, Quat::V_Identity ) );
		AddToWorld( object );
		return object;
	}

	void AddToWorld( TestObject& object )
	{
		m_World.AddBody( &object.body );
		m_World.AddCollider( object.collider.get() );
		object.bAdded = true;
	}

	void RemoveFromWorld( TestObject& object )
	{
		m_World.RemoveCollider( object.collider.get() );
		m_World.RemoveBody( &object.body );
		object.bAdded = false;
	}

	void Step() { m_World.Update( m_World.GetStepTime() * 1.001f ); }

	// Note: Sorted, to compare with the ones found by testing every two
	PairList GetPairs() const
	{
		PairList pairs;
		for( const ColliderPair& pair : m_World.GetPairs() )
		{
			pairs.push_back( std::minmax<const Collider*>( pair.first, pair.second ) );
		}
		std::sort( pairs.begin(), pairs.end() );
		return pairs;
	}

	// Note: Nearer than the contact margin and as far as they can move in the step is a pair already. The world works out how far
	// when the step starts, the same as it does here
	PairList TestEveryPair()
	{
		for( const std::unique_ptr<TestObject>& object : m_Objects )
		{
			if( object->bAdded )
			{
				m_World.UpdateCollider( object->collider.get() );
			}
		}

		auto isDynamic = []( const Collider& collider ) { return collider.GetBody() != nullptr && collider.GetBody()->GetType() == BodyType::Dynamic; };

		PairList pairs;
		for( u64 i = 0; i < m_Objects.size(); ++i )
		{
			for( u64 j = i + 1; j < m_Objects.size(); ++j )
			{
				const Collider&   first        = *m_Objects[i]->collider;
				const Collider&   second       = *m_Objects[j]->collider;
				const BoundingBox firstBounds  = first.GetBounds();
				const BoundingBox secondBounds = second.GetBounds();
				const float       margin       = ContactManifold::kMargin + first.GetReach() + second.GetReach();
				const Vec3        low          = Max( firstBounds.min, secondBounds.min );
				const Vec3        gap          = Max( low - firstBounds.max, low - secondBounds.max ) - Vec3( Scalar( margin ) );
				if( m_Objects[i]->bAdded && m_Objects[j]->bAdded && first.GetCollisionFlags().GetResponse( second.GetCollisionFlags() ) == CollisionResponse::Resolve && ( isDynamic( first ) || isDynamic( second ) )
				    && gap.x <= 0.0f && gap.y <= 0.0f && gap.z <= 0.0f )
				{
					pairs.push_back( std::minmax( &first, &second ) );
				}
			}
		}
		std::sort( pairs.begin(), pairs.end() );
		return pairs;
	}

	// Note: Before the world, which must not outlive what it points to
	std::vector<std::unique_ptr<TestObject>> m_Objects;
	PhysicsWorld                             m_World;
};
} // namespace

TEST_F( BroadPhaseTests, MatchesTestingEveryPairWhileEverythingChanges )
{
	std::mt19937                          random( 7 );
	std::uniform_real_distribution<float> place( -6.0f, 6.0f );
	std::uniform_real_distribution<float> size( 0.2f, 1.2f );
	auto                                  makeVector = [&]() { return Vec3( place( random ), place( random ), place( random ) ); };

	for( int i = 0; i < 120; ++i )
	{
		unique<Collider> collider;
		if( i % 3 == 0 )
		{
			collider = new_unique<SphereCollider>( size( random ) );
		}
		else if( i % 3 == 1 )
		{
			collider = new_unique<BoxCollider>( Vec3( size( random ), size( random ), size( random ) ) );
		}
		else
		{
			collider = new_unique<CapsuleCollider>( size( random ), size( random ) );
		}
		TestObject&     object = Add( makeVector(), i % 4 != 0, std::move( collider ) );
		CollisionFlags& flags  = object.collider->GetCollisionFlags();
		flags.types            = 1u << ( i % 5 );
		flags.SetResponse( i % 7 == 0 ? 0b10010 : 0, i % 2 == 0 ? CollisionResponse::Ignore : CollisionResponse::Detect );
		object.body.SetType( static_cast<BodyType>( i % 11 % 3 ) );
		object.body.SetLinearVelocity( makeVector() );
		object.body.SetAngularVelocity( makeVector() );
		m_World.UpdateCollider( object.collider.get() );
	}

	u64 pairCount = 0;
	for( int step = 0; step < 300; ++step )
	{
		// Note: As the pairs are from when the step starts
		const PairList expected = TestEveryPair();
		Step();
		ASSERT_EQ( GetPairs(), expected ) << step;
		pairCount += expected.size();

		TestObject& changed = *m_Objects[static_cast<u64>( step * 37 ) % m_Objects.size()];
		if( step % 3 == 0 )
		{
			changed.bAdded ? RemoveFromWorld( changed ) : AddToWorld( changed );
		}
		else if( step % 3 == 1 )
		{
			changed.body.SetType( static_cast<BodyType>( step % 5 % 3 ) );
		}
		else if( changed.bAdded )
		{
			const RigidTransform pose( makeVector(), GetQuatFromEuler( makeVector() * Scalar( 30.0f ) ) );
			changed.body.Place( pose );
			changed.collider->SetPose( pose );
			m_World.UpdateCollider( changed.collider.get() );
		}

		// Note: Back inside, or they would soon be too far apart to meet
		for( const std::unique_ptr<TestObject>& object : m_Objects )
		{
			const Vec3 center = object->body.GetCentroid();
			if( center.Length() > 10.0f )
			{
				object->body.SetLinearVelocity( -center );
			}
		}
	}
	EXPECT_GT( pairCount, 5000u );
}

TEST_F( BroadPhaseTests, OnlyPairsWithADynamicBody )
{
	TestObject& first  = Add( Vec3::V_Zero );
	TestObject& second = Add( Vec3( 0.5f, 0.0f, 0.0f ) );
	TestObject& ground = Add( Vec3( 0.0f, 0.5f, 0.0f ), false );
	Step();
	EXPECT_EQ( m_World.GetPairs().size(), 3u );

	first.body.SetType( BodyType::Kinematic );
	second.body.SetType( BodyType::Static );
	Step();
	EXPECT_TRUE( m_World.GetPairs().empty() );

	second.body.SetType( BodyType::Dynamic );
	Step();
	EXPECT_EQ( m_World.GetPairs().size(), 2u );

	RemoveFromWorld( ground );
	EXPECT_EQ( m_World.GetPairs().size(), 1u );
}

TEST_F( BroadPhaseTests, ContactsAreThePairsThatReallyTouch )
{
	TestObject& first = Add( Vec3::V_Zero );
	Add( Vec3( 0.8f, 0.0f, 0.0f ) );
	TestObject& corner = Add( Vec3( 0.0f, -0.9f, -0.9f ) );
	Step();

	// Note: The corner one only overlaps the first one's box
	EXPECT_EQ( m_World.GetPairs().size(), 3u );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );

	const Contact& contact = m_World.GetContacts()[0];
	EXPECT_EQ( contact.first, first.collider.get() );
	EXPECT_NEAR( contact.manifold.normal.x, 1.0f, 1e-5f );
	EXPECT_NEAR( contact.manifold.GetDepth(), 0.2f, 1e-5f );

	RemoveFromWorld( corner );
	EXPECT_EQ( m_World.GetContacts().size(), 1u );
	RemoveFromWorld( first );
	EXPECT_TRUE( m_World.GetContacts().empty() );
}

TEST_F( BroadPhaseTests, ResettingAssertsForAColliderLeftBehind )
{
	TestObject& object = Add( Vec3::V_Zero );
	m_World.RemoveBody( &object.body );
	ExpectAsserts expected( 1 );
	m_World.Reset();
}
