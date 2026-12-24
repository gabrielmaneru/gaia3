#include "testActors.h"
#include "testAsserts.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/physicsWorld.h>
#include <core/physics/rigidBody.h>

#include <gtest/gtest.h>

#include <random>
#include <string>
#include <utility>
#include <vector>

namespace
{
// Keeps a list of what its actor is told. Each entry starts with the name of the entity
class TestEntity : public TestPhysicsEntity
{
public:
	TestEntity( std::string name, std::vector<std::string>& calls )
	    : m_Name( std::move( name ) ), m_Calls( calls )
	{
	}

	void OnCollisionStarted( PhysicsActor& other ) override { m_Calls.push_back( m_Name + " + " + GetName( other ) ); }
	void OnCollisionEnded( PhysicsActor& other ) override { m_Calls.push_back( m_Name + " - " + GetName( other ) ); }

private:
	static const std::string& GetName( const PhysicsActor& actor ) { return static_cast<const TestEntity*>( actor.GetEntity() )->m_Name; }

	std::string               m_Name;
	std::vector<std::string>& m_Calls;
};

void SetResponse( PhysicsActor& actor, u32 otherTypes, CollisionResponse response )
{
	CollisionFlags flags = actor.GetCollider().GetCollisionFlags();
	flags.SetResponse( otherTypes, response );
	actor.SetCollisionFlags( flags );
}

void SetTypes( PhysicsActor& actor, u32 types )
{
	CollisionFlags flags = actor.GetCollider().GetCollisionFlags();
	flags.types          = types;
	actor.SetCollisionFlags( flags );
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

	// Note: The zone only detects
	Object& AddZone( const std::string& name, const Vec3& position, bool bMoves = false )
	{
		Object& object = Add( name, position, bMoves );
		SetResponse( object.actor, CollisionFlags::kAll, CollisionResponse::Detect );
		return object;
	}

	void Remove( Object& object ) { m_World.DestroyActor( &object.actor ); }

	void Step() { m_World.Update( m_World.GetStepTime() * 1.0001f ); }

	// Note: Gives the calls since the last time, and clears the list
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
		object.actor.SetLinearVelocity( makeVector() * Scalar( 8.0f ) );
		CollisionFlags flags;
		flags.types = 1u << i % 3;
		flags.SetResponse( CollisionFlags::kAll, i % 7 == 0 ? CollisionResponse::Detect : CollisionResponse::Resolve );
		object.actor.SetCollisionFlags( flags );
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
		filter.ignored    = &m_Objects[static_cast<u64>( i ) % m_Objects.size()]->actor;
		auto isFound      = [&filter]( const PhysicsActor& actor ) {
			const CollisionFlags& flags = actor.GetCollider().GetCollisionFlags();
			return &actor != filter.ignored && ( flags.types & filter.types ) != 0 && ( filter.bDetectors || flags.resolve != 0 );
		};

		const RigidTransform       pose( makeVector() * Scalar( 5.0f ), makeRotation() );
		const Ray                  ray( pose.position, makeVector() );
		const unique<Collider>     asking     = makeCollider( i );
		constexpr float            kLength    = 9.0f;
		float                      nearestRay = kLength;
		bool                       bRay       = false;
		std::vector<PhysicsActor*> touching;
		for( const unique<Object>& object : m_Objects )
		{
			const Collider&      collider  = object->actor.GetCollider();
			const RigidTransform otherPose = object->actor.GetPose();
			RayHit               hit;
			if( !isFound( object->actor ) )
				continue;

			if( RaycastTransformed( collider, otherPose, ray, nearestRay, hit ) )
			{
				nearestRay = hit.distance;
				bRay       = true;
			}
			if( AreTouching( *asking, pose, collider, otherPose ) )
			{
				touching.push_back( &object->actor );
			}
		}

		QueryHit hit;
		ASSERT_EQ( m_World.Raycast( ray, kLength, hit, filter ), bRay ) << "query " << i;
		if( bRay )
		{
			EXPECT_NEAR( hit.distance, nearestRay, 1e-4f );
			EXPECT_TRUE( isFound( *hit.actor ) );
		}
		ASSERT_EQ( m_World.Overlap( *asking, pose, filter ), touching ) << "query " << i;
		hitCount += bRay ? 1 : 0;
		touchCount += static_cast<u32>( touching.size() );
	}
	EXPECT_GT( hitCount, 100u );
	EXPECT_GT( touchCount, 100u );
}

// Note: The turn takes the body out of the box that it had when the step started
TEST_F( WorldQueriesTests, FindABodyWhereTheLastStepLeftIt )
{
	Object& object = Add( "bar", Vec3::V_Zero, true, new_unique<BoxCollider>( Vec3( 5.0f, 0.1f, 0.1f ) ) );
	object.actor.SetBodyType( BodyType::Kinematic );
	object.actor.SetAngularVelocity( Vec3( 0.0f, 0.0f, ToRadians( 45.0f ) / m_World.GetStepTime() ) );
	Step();

	QueryHit hit;
	ASSERT_TRUE( m_World.Raycast( Ray( Vec3( 3.0f, 3.0f, 5.0f ), Vec3( 0.0f, 0.0f, -1.0f ) ), 10.0f, hit ) );
	EXPECT_EQ( hit.actor, &object.actor );
}

TEST_F( WorldQueriesTests, AnEmptyWorldHasNothing )
{
	QueryHit hit;
	EXPECT_FALSE( m_World.Raycast( Ray( Vec3::V_Zero, Vec3::V_Up ), 10.0f, hit ) );
	EXPECT_TRUE( m_World.Overlap( SphereCollider( 1.0f ), RigidTransform::V_Identity ).empty() );
}

// Note: Shapes that push each other have a contact a bit before they touch, which doesn't count as touching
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
	EXPECT_TRUE( ball.actor.GetLinearVelocity() == Vec3::V_Zero );
	EXPECT_TRUE( other.actor.GetLinearVelocity() == Vec3::V_Zero );

	const RigidTransform beside( Vec3( -1.005f, 0.0f, 0.0f ), Quat::V_Identity );
	EXPECT_TRUE( m_World.Overlap( SphereCollider( 0.5f ), beside ).empty() );
}

TEST_F( WorldQueriesTests, BothAreToldOnceWhenTheyStartAndStopTouching )
{
	Object& zone = AddZone( "zone", Vec3::V_Zero );
	Object& ball = Add( "ball", Vec3( -3.0f, 0.0f, 0.0f ) );
	ball.actor.SetLinearVelocity( Vec3( 6.0f, 0.0f, 0.0f ) );

	Step();
	EXPECT_TRUE( TakeCalls().empty() );
	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone + ball", "ball + zone" } ) );
	ASSERT_EQ( m_World.GetDetectedPairs().size(), 1u );
	EXPECT_EQ( m_World.GetDetectedPairs()[0].first, &zone.actor );

	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone - ball", "ball - zone" } ) );

	// Note: The ball wasn't pushed
	EXPECT_TRUE( ball.actor.GetLinearVelocity() == Vec3( 6.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( m_World.GetContacts().empty() );
}

// Note: The ball goes through the whole zone in one frame
TEST_F( WorldQueriesTests, AZoneCrossedBetweenTwoFramesIsToldBoth )
{
	AddZone( "zone", Vec3::V_Zero );
	Object& ball = Add( "ball", Vec3( -1.5f, 0.0f, 0.0f ) );
	ball.actor.SetLinearVelocity( Vec3( 80.0f, 0.0f, 0.0f ) );
	m_World.SetStepRate( 240 );
	m_World.Update( 0.05f );
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone + ball", "ball + zone", "zone - ball", "ball - zone" } ) );
}

// Note: The entity that is removed isn't told anything
TEST_F( WorldQueriesTests, RemovingOneOrChangingItsFlagsEndsTheCollision )
{
	Object& zone = AddZone( "zone", Vec3::V_Zero );
	Object& ball = Add( "ball", Vec3( 0.2f, 0.0f, 0.0f ) );
	Step();
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone + ball", "ball + zone" } ) );

	// Note: Now the zone pushes instead of detecting
	SetResponse( zone.actor, CollisionFlags::kAll, CollisionResponse::Resolve );
	Step();
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone - ball", "ball - zone" } ) );
	EXPECT_EQ( m_World.GetContacts().size(), 1u );

	SetResponse( ball.actor, CollisionFlags::kAll, CollisionResponse::Detect );
	Step();
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone + ball", "ball + zone" } ) );
	EXPECT_TRUE( m_World.GetContacts().empty() );
	SetResponse( ball.actor, CollisionFlags::kAll, CollisionResponse::Ignore );
	Step();
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone - ball", "ball - zone" } ) );

	SetResponse( ball.actor, CollisionFlags::kAll, CollisionResponse::Detect );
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
	door.actor.SetBodyType( BodyType::Kinematic );
	Object& moving = AddZone( "moving", Vec3( 0.0f, 0.0f, 0.2f ), true );
	moving.actor.SetBodyType( BodyType::Kinematic );
	Step();
	EXPECT_EQ( TakeCalls(), ( Calls{ "zone + door", "door + zone", "zone + moving", "moving + zone", "wall + moving", "moving + wall", "door + moving", "moving + door" } ) );
}

TEST_F( WorldQueriesTests, OneColliderRespondsToEachTypeInItsOwnWay )
{
	constexpr u32 kWall   = 1u << 1;
	constexpr u32 kPlayer = 1u << 2;
	constexpr u32 kDebris = 1u << 3;

	Object& bullet = Add( "bullet", Vec3::V_Zero );
	SetResponse( bullet.actor, kPlayer, CollisionResponse::Detect );
	SetResponse( bullet.actor, kDebris, CollisionResponse::Ignore );
	SetTypes( Add( "wall", Vec3( 0.8f, 0.0f, 0.0f ), false ).actor, kWall );
	SetTypes( Add( "player", Vec3( 0.0f, 0.8f, 0.0f ), false ).actor, kPlayer );
	SetTypes( Add( "debris", Vec3( 0.0f, 0.0f, 0.8f ), false ).actor, kDebris );
	Step();

	EXPECT_EQ( TakeCalls(), ( Calls{ "bullet + player", "player + bullet" } ) );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	EXPECT_EQ( m_World.GetContacts()[0].second, &m_Objects[1]->actor.GetBody() );
	EXPECT_EQ( m_World.GetPairs().size(), 1u );
}
