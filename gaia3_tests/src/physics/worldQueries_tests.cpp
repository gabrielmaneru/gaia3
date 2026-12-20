#include "testActors.h"
#include "testAsserts.h"

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/contacts/contacts.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>

#include <gtest/gtest.h>

#include <random>
#include <string>
#include <utility>
#include <vector>

namespace
{
// Writes down what its actor is told, its own name first
class TestEntity : public TestPhysicsEntity
{
public:
	TestEntity( std::string name, std::vector<std::string>& calls )
	    : m_Name( std::move( name ) ), m_Calls( calls )
	{
	}

	void OnCollisionStarted( u32 body, PhysicsActor& other, u32 otherBody ) override { m_Calls.push_back( m_Name + " + " + GetName( other ) ); }
	void OnCollisionEnded( u32 body, PhysicsActor& other, u32 otherBody ) override { m_Calls.push_back( m_Name + " - " + GetName( other ) ); }

private:
	static const std::string& GetName( const PhysicsActor& actor ) { return static_cast<const TestEntity*>( actor.GetEntity() )->m_Name; }

	std::string               m_Name;
	std::vector<std::string>& m_Calls;
};

void SetResponse( Collider& collider, u32 otherTypes, CollisionResponse response )
{
	CollisionFlags flags = collider.GetCollisionFlags();
	flags.SetResponse( otherTypes, response );
	collider.SetCollisionFlags( flags );
}

void SetTypes( Collider& collider, u32 types )
{
	CollisionFlags flags = collider.GetCollisionFlags();
	flags.types          = types;
	collider.SetCollisionFlags( flags );
}

class WorldQueriesTests : public testing::Test
{
protected:
	using Calls = std::vector<std::string>;

	struct Object
	{
		Object( const std::string& name, Calls& calls, PhysicsActor& added )
		    : actor( added ), entity( name, calls )
		{
			actor.SetEntity( &entity );
		}

		PhysicsActor& actor;
		TestEntity    entity;
	};

	void SetUp() override { m_World.SetGravity( Vec3::V_Zero ); }

	Object& Add( const std::string& name, const Vec3& position, bool bMoves = true, unique<Collider> collider = new_unique<SphereCollider>( 0.5f ) )
	{
		PhysicsActor& actor = AddActor( m_World, std::move( collider ), RigidTransform( position, Quat::V_Identity ), bMoves ? BodyType::Dynamic : BodyType::Static );
		return *m_Objects.emplace_back( new_unique<Object>( name, m_Calls, actor ) );
	}

	// Note: Only detects
	Object& AddZone( const std::string& name, const Vec3& position, bool bMoves = false )
	{
		Object& object = Add( name, position, bMoves );
		SetResponse( object.actor.GetCollider(), CollisionFlags::kAll, CollisionResponse::Detect );
		return object;
	}

	void Remove( Object& object ) { m_World.DestroyActor( &object.actor ); }

	void Step() { m_World.Update( m_World.GetStepTime() * 1.0001f ); }

	// Note: The calls since the last time
	Calls TakeCalls() { return std::exchange( m_Calls, {} ); }

	Calls                       m_Calls;
	std::vector<unique<Object>> m_Objects;
	PhysicsWorld                m_World;
};
} // namespace

TEST_F( WorldQueriesTests, MatchTestingEveryColliderWhileTheyMove )
{
	std::mt19937                          random( 3 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	auto                                  makeVector   = [&]() { return Vec3( unit( random ), unit( random ), unit( random ) ); };
	auto                                  makeRotation = [&]() { return GetQuatFromEuler( makeVector() * Scalar( 180.0f ) ); };
	auto                                  makeCollider = [&]( int i ) -> unique<Collider> {
		if( i % 3 == 0 )
			return new_unique<SphereCollider>( 0.4f + 0.2f * unit( random ) );
		if( i % 3 == 1 )
			return new_unique<BoxCollider>( Vec3( 0.6f, 0.6f, 0.6f ) + makeVector() * Scalar( 0.4f ) );
		return new_unique<CapsuleCollider>( 0.4f + 0.2f * unit( random ), 0.5f + 0.3f * unit( random ) );
	};
	for( int i = 0; i < 80; ++i )
	{
		Object& object = Add( "", makeVector() * Scalar( 5.0f ), i % 2 == 0, makeCollider( i ) );
		object.actor.SetBodyType( i % 2 == 0 ? BodyType::Kinematic : BodyType::Static );
		object.actor.GetBody().SetLinearVelocity( makeVector() * Scalar( 8.0f ) );
		CollisionFlags flags;
		flags.types = 1u << i % 3;
		flags.SetResponse( CollisionFlags::kAll, i % 7 == 0 ? CollisionResponse::Detect : CollisionResponse::Resolve );
		object.actor.GetCollider().SetCollisionFlags( flags );
	}

	u32 hitCount   = 0;
	u32 touchCount = 0;
	for( int i = 0; i < 400; ++i )
	{
		if( i % 20 == 0 )
		{
			Step();
		}

		QueryFilter filter;
		filter.types      = i % 4 == 0 ? 0b011 : CollisionFlags::kAll;
		filter.bDetectors = i % 3 == 0;
		filter.ignored    = &m_Objects[static_cast<u64>( i ) % m_Objects.size()]->actor.GetCollider();
		auto isFound      = [&filter]( const Collider& collider ) {
			const CollisionFlags& flags = collider.GetCollisionFlags();
			return &collider != filter.ignored && ( flags.types & filter.types ) != 0 && ( filter.bDetectors || flags.resolve != 0 );
		};

		const RigidTransform   pose( makeVector() * Scalar( 5.0f ), makeRotation() );
		const Ray              ray( pose.position, makeVector() );
		const unique<Collider> asking  = makeCollider( i );
		constexpr float        kLength = 9.0f;
		asking->SetPose( pose );

		float                  nearestRay = kLength;
		bool                   bRay       = false;
		std::vector<Collider*> touching;
		for( const unique<Object>& object : m_Objects )
		{
			Collider& collider = object->actor.GetCollider();
			RayHit    hit;
			if( !isFound( collider ) )
				continue;

			if( collider.Raycast( ray, nearestRay, hit ) )
			{
				nearestRay = hit.distance;
				bRay       = true;
			}
			if( AreTouching( *asking, collider ) )
			{
				touching.push_back( &collider );
			}
		}

		QueryHit hit;
		ASSERT_EQ( m_World.Raycast( ray, kLength, hit, filter ), bRay ) << "query " << i;
		if( bRay )
		{
			EXPECT_FLOAT_EQ( hit.distance, nearestRay );
			EXPECT_TRUE( isFound( *hit.collider ) );
		}
		ASSERT_EQ( m_World.Overlap( *asking, filter ), touching ) << "query " << i;
		hitCount += bRay ? 1 : 0;
		touchCount += static_cast<u32>( touching.size() );
	}
	EXPECT_GT( hitCount, 100u );
	EXPECT_GT( touchCount, 100u );
}

// Note: Turning takes it out of the box it started the step with
TEST_F( WorldQueriesTests, FindABodyWhereTheLastStepLeftIt )
{
	Object& object = Add( "bar", Vec3::V_Zero, true, new_unique<BoxCollider>( Vec3( 5.0f, 0.1f, 0.1f ) ) );
	object.actor.GetBody().SetType( BodyType::Kinematic );
	object.actor.GetBody().SetAngularVelocity( Vec3( 0.0f, 0.0f, ToRadians( 45.0f ) / m_World.GetStepTime() ) );
	Step();

	QueryHit hit;
	ASSERT_TRUE( m_World.Raycast( Ray( Vec3( 3.0f, 3.0f, 5.0f ), Vec3( 0.0f, 0.0f, -1.0f ) ), 10.0f, hit ) );
	EXPECT_EQ( hit.collider, &object.actor.GetCollider() );
}

TEST_F( WorldQueriesTests, AnEmptyWorldHasNothing )
{
	QueryHit hit;
	EXPECT_FALSE( m_World.Raycast( Ray( Vec3::V_Zero, Vec3::V_Up ), 10.0f, hit ) );
	EXPECT_TRUE( m_World.Overlap( SphereCollider( 1.0f ) ).empty() );
}

// Note: Two that push each other already have a contact a little before they meet, which doesn't make them touch
TEST_F( WorldQueriesTests, OnesJustApartAreNotTouching )
{
	AddZone( "zone", Vec3::V_Zero );
	Object& ball  = Add( "ball", Vec3( 1.005f, 0.0f, 0.0f ) );
	Object& other = Add( "other", Vec3( 2.01f, 0.0f, 0.0f ) );
	Step();
	EXPECT_TRUE( TakeCalls().empty() );
	EXPECT_TRUE( m_World.GetDetectedPairs().empty() );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	EXPECT_FALSE( m_World.GetContacts()[0].manifold.IsTouching() );
	EXPECT_TRUE( ball.actor.GetBody().GetLinearVelocity() == Vec3::V_Zero );
	EXPECT_TRUE( other.actor.GetBody().GetLinearVelocity() == Vec3::V_Zero );

	SphereCollider asking( 0.5f );
	asking.SetPose( RigidTransform( Vec3( -1.005f, 0.0f, 0.0f ), Quat::V_Identity ) );
	EXPECT_TRUE( m_World.Overlap( asking ).empty() );
}

TEST_F( WorldQueriesTests, BothAreToldOnceWhenTheyStartAndStopTouching )
{
	Object& zone = AddZone( "zone", Vec3::V_Zero );
	Object& ball = Add( "ball", Vec3( -3.0f, 0.0f, 0.0f ) );
	ball.actor.GetBody().SetLinearVelocity( Vec3( 6.0f, 0.0f, 0.0f ) );

	Step();
	EXPECT_TRUE( TakeCalls().empty() );
	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone + ball", "ball + zone" } ) );
	ASSERT_EQ( m_World.GetDetectedPairs().size(), 1u );
	EXPECT_EQ( m_World.GetDetectedPairs()[0].first, &zone.actor.GetCollider() );

	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone - ball", "ball - zone" } ) );

	// Note: And nothing was pushed
	EXPECT_TRUE( ball.actor.GetBody().GetLinearVelocity() == Vec3( 6.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( m_World.GetContacts().empty() );
}

// Note: Crosses all of it in one frame
TEST_F( WorldQueriesTests, AZoneCrossedBetweenTwoFramesIsToldBoth )
{
	AddZone( "zone", Vec3::V_Zero );
	Object& ball = Add( "ball", Vec3( -1.5f, 0.0f, 0.0f ) );
	ball.actor.GetBody().SetLinearVelocity( Vec3( 80.0f, 0.0f, 0.0f ) );
	m_World.SetStepRate( 240 );
	m_World.Update( 0.05f );
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone + ball", "ball + zone", "zone - ball", "ball - zone" } ) );
}

// Note: The one removed is told nothing
TEST_F( WorldQueriesTests, RemovingOneOrChangingItsFlagsEndsTheCollision )
{
	Object& zone = AddZone( "zone", Vec3::V_Zero );
	Object& ball = Add( "ball", Vec3( 0.2f, 0.0f, 0.0f ) );
	Step();
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone + ball", "ball + zone" } ) );

	// Note: From then on it pushes
	SetResponse( zone.actor.GetCollider(), CollisionFlags::kAll, CollisionResponse::Resolve );
	Step();
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone - ball", "ball - zone" } ) );
	EXPECT_EQ( m_World.GetContacts().size(), 1u );

	SetResponse( ball.actor.GetCollider(), CollisionFlags::kAll, CollisionResponse::Detect );
	Step();
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone + ball", "ball + zone" } ) );
	EXPECT_TRUE( m_World.GetContacts().empty() );
	SetResponse( ball.actor.GetCollider(), CollisionFlags::kAll, CollisionResponse::Ignore );
	Step();
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone - ball", "ball - zone" } ) );

	SetResponse( ball.actor.GetCollider(), CollisionFlags::kAll, CollisionResponse::Detect );
	Step();
	TakeCalls();
	Remove( ball );
	EXPECT_EQ( TakeCalls(), Calls{ "zone - ball" } );
	EXPECT_TRUE( m_World.GetDetectedPairs().empty() );
	Step();
	EXPECT_TRUE( TakeCalls().empty() );
}

TEST_F( WorldQueriesTests, OneWithoutAnEntityIsStillDetected )
{
	Object& zone = AddZone( "zone", Vec3::V_Zero );
	Object& ball = Add( "ball", Vec3( 0.2f, 0.0f, 0.0f ) );
	zone.actor.SetEntity( nullptr );
	ball.actor.SetEntity( nullptr );
	Step();
	EXPECT_EQ( m_World.GetDetectedPairs().size(), 1u );
	Remove( ball );
	EXPECT_TRUE( m_World.GetDetectedPairs().empty() );
	EXPECT_TRUE( TakeCalls().empty() );
}

TEST_F( WorldQueriesTests, DetectingNeedsOneOfThemToMove )
{
	AddZone( "zone", Vec3::V_Zero );
	Add( "wall", Vec3( 0.2f, 0.0f, 0.0f ), false );
	Object& door = Add( "door", Vec3( 0.0f, 0.2f, 0.0f ) );
	door.actor.GetBody().SetType( BodyType::Kinematic );
	Object& moving = AddZone( "moving", Vec3( 0.0f, 0.0f, 0.2f ), true );
	moving.actor.GetBody().SetType( BodyType::Kinematic );
	Step();
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone + door", "door + zone", "zone + moving", "moving + zone", "wall + moving", "moving + wall", "door + moving", "moving + door" } ) );
}

TEST_F( WorldQueriesTests, OneColliderRespondsToEachTypeInItsOwnWay )
{
	constexpr u32 kWall   = 1u << 1;
	constexpr u32 kPlayer = 1u << 2;
	constexpr u32 kDebris = 1u << 3;

	Object& bullet = Add( "bullet", Vec3::V_Zero );
	SetResponse( bullet.actor.GetCollider(), kPlayer, CollisionResponse::Detect );
	SetResponse( bullet.actor.GetCollider(), kDebris, CollisionResponse::Ignore );
	SetTypes( Add( "wall", Vec3( 0.8f, 0.0f, 0.0f ), false ).actor.GetCollider(), kWall );
	SetTypes( Add( "player", Vec3( 0.0f, 0.8f, 0.0f ), false ).actor.GetCollider(), kPlayer );
	SetTypes( Add( "debris", Vec3( 0.0f, 0.0f, 0.8f ), false ).actor.GetCollider(), kDebris );
	Step();

	EXPECT_EQ( TakeCalls(), ( Calls{ "bullet + player", "player + bullet" } ) );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	EXPECT_EQ( m_World.GetContacts()[0].second, &m_Objects[1]->actor.GetCollider() );
	EXPECT_EQ( m_World.GetPairs().size(), 1u );
}
