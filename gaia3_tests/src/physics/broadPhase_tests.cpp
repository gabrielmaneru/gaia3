#include "testActors.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/quaternionTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/contacts/contactManifold.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <utility>
#include <vector>

namespace
{
using PairList = std::vector<std::pair<const PhysicsActor*, const PhysicsActor*>>;

class BroadPhaseTests : public testing::Test
{
protected:
	void SetUp() override { m_World.SetGravity( Vec3::V_Zero ); }

	PhysicsActor& Add( const Vec3& position, BodyType type = BodyType::Dynamic, unique<Collider> collider = new_unique<SphereCollider>( 0.5f ) )
	{
		return AddActor( m_World, std::move( collider ), RigidTransform( position, Quat::V_Identity ), type );
	}

	void Step() { m_World.Update( m_World.GetStepTime() * 1.001f ); }

	// Note: Sorted, to compare them with the ones that TestEveryPair finds
	PairList GetPairs() const
	{
		PairList pairs;
		for( const ActorPair& pair : m_World.GetPairs() )
		{
			pairs.push_back( std::minmax<const PhysicsActor*>( pair.first, pair.second ) );
		}
		std::sort( pairs.begin(), pairs.end() );
		return pairs;
	}

	// Note: Two shapes are a pair when they are nearer than the contact margin plus how far they can move in the step. The world computes that
	// distance when the step starts, in the same way as here
	PairList TestEveryPair()
	{
		for( const unique<PhysicsActor>& actor : m_World.GetActors() )
		{
			actor->SetBodyType( actor->GetBodyType() );
		}

		auto isDynamic = []( const PhysicsActor& actor ) { return actor.GetBodyType() == BodyType::Dynamic; };

		const std::vector<unique<PhysicsActor>>& actors = m_World.GetActors();
		PairList                                 pairs;
		for( u64 i = 0; i < actors.size(); ++i )
		{
			for( u64 j = i + 1; j < actors.size(); ++j )
			{
				const PhysicsActor& first        = *actors[i];
				const PhysicsActor& second       = *actors[j];
				const BoundingBox   firstBounds  = first.GetCollider().GetBounds().Transformed( first.GetPose() );
				const BoundingBox   secondBounds = second.GetCollider().GetBounds().Transformed( second.GetPose() );
				const float         margin       = ContactManifold::kMargin + first.GetBody().GetReach() + second.GetBody().GetReach();
				const Vec3          low          = Max( firstBounds.min, secondBounds.min );
				const Vec3          gap          = Max( low - firstBounds.max, low - secondBounds.max ) - Vec3( Scalar( margin ) );
				if( first.GetCollider().GetCollisionFlags().GetResponse( second.GetCollider().GetCollisionFlags() ) == CollisionResponse::Resolve && ( isDynamic( first ) || isDynamic( second ) )
				    && gap.x <= 0.0f && gap.y <= 0.0f && gap.z <= 0.0f )
				{
					pairs.push_back( std::minmax( &first, &second ) );
				}
			}
		}
		std::sort( pairs.begin(), pairs.end() );
		return pairs;
	}

	PhysicsWorld m_World;
};
} // namespace

TEST_F( BroadPhaseTests, MatchesTestingEveryPairWhileEverythingChanges )
{
	std::mt19937                          random( 7 );
	std::uniform_real_distribution<float> place( -6.0f, 6.0f );
	std::uniform_real_distribution<float> size( 0.2f, 1.2f );
	auto                                  makeVector = [&]() { return Vec3( place( random ), place( random ), place( random ) ); };

	auto addRandom = [&]( int i ) {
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
		const BodyType type  = i % 4 == 0 ? BodyType::Static : static_cast<BodyType>( i % 11 % 3 );
		PhysicsActor&  actor = Add( makeVector(), type, std::move( collider ) );
		CollisionFlags flags;
		flags.types = 1u << ( i % 5 );
		flags.SetResponse( i % 7 == 0 ? 0b10010 : 0, i % 2 == 0 ? CollisionResponse::Ignore : CollisionResponse::Detect );
		actor.SetCollisionFlags( flags );
		actor.SetVelocity( makeVector(), makeVector() );
		return &actor;
	};

	// Note: Null for the ones that were destroyed
	std::vector<PhysicsActor*> actors;
	for( int i = 0; i < 120; ++i )
	{
		actors.push_back( addRandom( i ) );
	}

	u64 pairCount = 0;
	for( int step = 0; step < 300; ++step )
	{
		// Note: Computed before the step, as the world finds the pairs when the step starts
		const PairList expected = TestEveryPair();
		Step();
		ASSERT_EQ( GetPairs(), expected ) << step;
		pairCount += expected.size();

		const int      index   = ( step * 37 ) % 120;
		PhysicsActor*& changed = actors[index];
		if( step % 3 == 0 && changed != nullptr )
		{
			m_World.DestroyActor( changed );
			changed = nullptr;
		}
		else if( changed == nullptr )
		{
			changed = addRandom( index );
		}
		else if( step % 3 == 1 )
		{
			changed->SetBodyType( static_cast<BodyType>( step % 5 % 3 ) );
		}
		else
		{
			changed->SetInterpolatedPose( RigidTransform( makeVector(), GetQuatFromEuler( makeVector() * Scalar( 30.0f ) ) ) );
		}

		// Note: Turns them back toward the middle, or they would soon be too far apart to touch
		for( const unique<PhysicsActor>& actor : m_World.GetActors() )
		{
			const Vec3 center = actor->GetCentroid();
			if( center.Length() > 10.0f )
			{
				actor->SetLinearVelocity( -center );
			}
		}
	}
	EXPECT_GT( pairCount, 5000u );
}

TEST_F( BroadPhaseTests, OnlyPairsWithADynamicBody )
{
	PhysicsActor& first  = Add( Vec3::V_Zero );
	PhysicsActor& second = Add( Vec3( 0.5f, 0.0f, 0.0f ) );
	PhysicsActor& ground = Add( Vec3( 0.0f, 0.5f, 0.0f ), BodyType::Static );
	Step();
	EXPECT_EQ( m_World.GetPairs().size(), 3u );

	first.SetBodyType( BodyType::Kinematic );
	second.SetBodyType( BodyType::Static );
	Step();
	EXPECT_TRUE( m_World.GetPairs().empty() );

	second.SetBodyType( BodyType::Dynamic );
	Step();
	EXPECT_EQ( m_World.GetPairs().size(), 2u );

	m_World.DestroyActor( &ground );
	EXPECT_EQ( m_World.GetPairs().size(), 1u );
}

TEST_F( BroadPhaseTests, ContactsAreThePairsThatReallyTouch )
{
	PhysicsActor& first = Add( Vec3::V_Zero );
	Add( Vec3( 0.8f, 0.0f, 0.0f ) );
	PhysicsActor& corner = Add( Vec3( 0.0f, -0.9f, -0.9f ) );
	Step();

	// Note: The one in the corner only overlaps the first one's box
	EXPECT_EQ( m_World.GetPairs().size(), 3u );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );

	const Contact& contact = m_World.GetContacts()[0];
	EXPECT_EQ( contact.first, &first.GetBody() );
	EXPECT_NEAR( contact.manifold.normal.x, 1.0f, 1e-5f );
	EXPECT_NEAR( contact.manifold.GetDepth(), 0.2f, 1e-5f );

	m_World.DestroyActor( &corner );
	EXPECT_EQ( m_World.GetContacts().size(), 1u );
	m_World.DestroyActor( &first );
	EXPECT_TRUE( m_World.GetContacts().empty() );
}
