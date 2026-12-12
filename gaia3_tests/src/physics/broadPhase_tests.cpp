#include "testAsserts.h"

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>
#include <physics/collider.h>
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
	RigidBody body;
	Collider  collider;
	bool      bAdded = false;
};

ColliderShape MakeSphere( float radius )
{
	ColliderShape shape;
	shape.type   = ColliderType::Sphere;
	shape.radius = radius;
	return shape;
}

class BroadPhaseTests : public testing::Test
{
protected:
	void SetUp() override { m_World.SetGravity( Vec3::V_Zero ); }

	TestObject& Add( const Vec3& position, bool bBody = true )
	{
		m_Objects.push_back( std::make_unique<TestObject>() );
		TestObject& object = *m_Objects.back();
		object.collider.SetShape( MakeSphere( 0.5f ) );
		if( bBody )
		{
			object.body.Place( RigidTransform( position, Quat::V_Identity ) );
			object.collider.SetBody( &object.body );
		}
		object.collider.SetPose( RigidTransform( position, Quat::V_Identity ) );
		AddToWorld( object );
		return object;
	}

	void AddToWorld( TestObject& object )
	{
		m_World.AddBody( &object.body );
		m_World.AddCollider( &object.collider );
		object.bAdded = true;
	}

	void RemoveFromWorld( TestObject& object )
	{
		m_World.RemoveCollider( &object.collider );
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

	PairList TestEveryPair() const
	{
		auto isDynamic = []( const Collider& collider ) { return collider.GetBody() != nullptr && collider.GetBody()->GetType() == BodyType::Dynamic; };

		PairList pairs;
		for( u64 i = 0; i < m_Objects.size(); ++i )
		{
			for( u64 j = i + 1; j < m_Objects.size(); ++j )
			{
				const Collider&   first        = m_Objects[i]->collider;
				const Collider&   second       = m_Objects[j]->collider;
				const BoundingBox firstBounds  = first.GetShape().GetBounds( first.GetPose() );
				const BoundingBox secondBounds = second.GetShape().GetBounds( second.GetPose() );
				const Vec3        low          = Max( firstBounds.min, secondBounds.min );
				const Vec3        gap          = Max( low - firstBounds.max, low - secondBounds.max );
				if( m_Objects[i]->bAdded && m_Objects[j]->bAdded && first.CanTouch( second ) && ( isDynamic( first ) || isDynamic( second ) )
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
		TestObject&   object = Add( makeVector(), i % 4 != 0 );
		ColliderShape shape;
		shape.type       = static_cast<ColliderType>( i % 3 );
		shape.halfSize   = Vec3( size( random ), size( random ), size( random ) );
		shape.radius     = size( random );
		shape.halfHeight = size( random );
		object.collider.SetShape( shape );
		object.collider.SetTypeFlags( 1u << ( i % 5 ) );
		object.collider.SetIncludeFlags( i % 7 == 0 ? 0b01101 : Collider::kAllFlags );
		object.body.SetType( static_cast<BodyType>( i % 11 % 3 ) );
		object.body.SetLinearVelocity( makeVector() );
		object.body.SetAngularVelocity( makeVector() );
		m_World.UpdateCollider( &object.collider );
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
			changed.collider.SetPose( pose );
			m_World.UpdateCollider( &changed.collider );
		}

		// Note: Back inside, or they would soon be too far apart to meet
		for( const std::unique_ptr<TestObject>& object : m_Objects )
		{
			const Vec3 center = object->body.GetCenter();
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

TEST_F( BroadPhaseTests, EachNeedsToIncludeATypeOfTheOther )
{
	Collider& first  = Add( Vec3::V_Zero ).collider;
	Collider& second = Add( Vec3( 0.5f, 0.0f, 0.0f ) ).collider;
	first.SetTypeFlags( 1u << 31 );
	second.SetTypeFlags( 1u << 2 );
	Step();
	EXPECT_EQ( m_World.GetPairs().size(), 1u );

	first.SetIncludeFlags( 1u << 3 );
	Step();
	EXPECT_TRUE( m_World.GetPairs().empty() );

	first.SetIncludeFlags( 1u << 2 );
	second.SetIncludeFlags( ~( 1u << 31 ) );
	Step();
	EXPECT_TRUE( m_World.GetPairs().empty() );

	// Note: One of several types is enough, and no type touches nothing
	first.SetTypeFlags( 1u << 31 | 1u << 5 );
	Step();
	EXPECT_EQ( m_World.GetPairs().size(), 1u );
	first.SetTypeFlags( 0 );
	Step();
	EXPECT_TRUE( m_World.GetPairs().empty() );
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
	EXPECT_EQ( contact.first, &first.collider );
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
