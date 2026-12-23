#include "joints/jointTests.h"

#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/springJoint.h>
#include <core/utils/containers.h>

#include <gtest/gtest.h>

#include <vector>

// Boxes of one meter on a floor whose top is at 0
class IslandTests : public JointTests
{
protected:
	void SetUp() override
	{
		AddActor( m_World, new_unique<BoxCollider>( Vec3( 20.0f, 0.5f, 20.0f ) ), RigidTransform( Vec3( 0.0f, -0.5f, 0.0f ), Quat::V_Identity ), BodyType::Static );
	}

	PhysicsActor& AddBox( const Vec3& position, BodyType type = BodyType::Dynamic )
	{
		return AddObject( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ), RigidTransform( position, Quat::V_Identity ), 1.0f, type );
	}

	// Note: Each has one body
	static std::vector<PhysicsActor*> GetActorsOf( const Island& island )
	{
		std::vector<PhysicsActor*> actors;
		for( const RigidBody* body : island.bodies )
		{
			actors.push_back( body->GetActor() );
		}
		return actors;
	}

	const Island* FindIsland( const PhysicsActor& body ) const
	{
		for( const Island& island : m_World.GetIslands() )
		{
			if( Contains( GetActorsOf( island ), &body ) )
				return &island;
		}
		return nullptr;
	}

	// Note: False for one without an island
	bool IsIslandAsleep( const PhysicsActor& body ) const
	{
		const Island* island = FindIsland( body );
		return island != nullptr && island->bodies.front()->IsAsleep();
	}
};

TEST_F( IslandTests, EachStackOnTheSameFloorIsItsOwn )
{
	std::vector<PhysicsActor*> bodies;
	for( int i = 0; i < 6; ++i )
	{
		bodies.push_back( &AddBox( Vec3( i < 3 ? -3.0f : 3.0f, 0.5f + static_cast<float>( i % 3 ), 0.0f ) ) );
	}
	RunSeconds( 0.1f );
	ASSERT_EQ( m_World.GetIslands().size(), 2u );
	EXPECT_EQ( GetActorsOf( m_World.GetIslands()[0] ), std::vector<PhysicsActor*>( bodies.begin(), bodies.begin() + 3 ) );
	EXPECT_EQ( GetActorsOf( m_World.GetIslands()[1] ), std::vector<PhysicsActor*>( bodies.begin() + 3, bodies.end() ) );
	EXPECT_FALSE( m_World.GetIslands()[0].bodies.front()->IsAsleep() );

	RunSeconds( 1.0f );
	EXPECT_TRUE( m_World.GetIslands()[0].bodies.front()->IsAsleep() );
	EXPECT_TRUE( m_World.GetIslands()[1].bodies.front()->IsAsleep() );

	// Note: Only the one that is hit
	bodies[5]->ApplyImpulse( Vec3( 0.0f, 0.0f, 0.5f ) );
	RunSeconds( 2.0f * m_World.GetStepTime() );
	EXPECT_TRUE( IsIslandAsleep( *bodies[0] ) );
	EXPECT_FALSE( IsIslandAsleep( *bodies[3] ) );
}

// Note: The second is joined last, once the others have made islands in other orders
TEST_F( IslandTests, TouchingOneThatTouchesAnotherIsEnough )
{
	AddBox( Vec3( 0.0f, 0.5f, 0.0f ) );
	PhysicsActor& far = AddBox( Vec3( 6.0f, 0.5f, 0.0f ) );
	for( const float x : { 5.0f, 1.0f, 4.0f, 2.0f } )
	{
		AddBox( Vec3( x, 0.5f, 0.0f ) );
	}
	RunSeconds( m_World.GetStepTime() );
	EXPECT_EQ( m_World.GetIslands().size(), 2u );

	AddBox( Vec3( 3.0f, 0.5f, 0.0f ) );
	RunSeconds( m_World.GetStepTime() );
	ASSERT_EQ( m_World.GetIslands().size(), 1u );
	std::vector<PhysicsActor*> boxes;
	for( PhysicsActor* object : m_Objects )
	{
		boxes.push_back( object );
	}
	EXPECT_EQ( GetActorsOf( m_World.GetIslands()[0] ), boxes );

	// Note: And two again without one of the middle
	far.SetInterpolatedPose( RigidTransform( Vec3( 12.0f, 0.5f, 0.0f ), Quat::V_Identity ) );
	RunSeconds( m_World.GetStepTime() );
	EXPECT_EQ( m_World.GetIslands().size(), 2u );
}

TEST_F( IslandTests, AJointMakesOneOfTwoThatDontTouch )
{
	PhysicsActor& first  = AddBox( Vec3( -3.0f, 0.5f, 0.0f ) );
	PhysicsActor& second = AddBox( Vec3( 3.0f, 0.5f, 0.0f ) );
	SpringJoint&  joint  = AddJoint( MakeJointAt<SpringJoint>( &first, &second, first.GetCentroid(), second.GetCentroid() ) );
	RunSeconds( 1.0f );
	ASSERT_EQ( m_World.GetIslands().size(), 1u );
	EXPECT_TRUE( m_World.GetIslands()[0].bodies.front()->IsAsleep() );

	// Note: One joined to the world is still alone
	RemoveJoint( joint );
	AddJoint( MakeJointAt<BallJoint>( nullptr, &first, RigidTransform( first.GetCentroid(), Quat::V_Identity ) ) );
	RunSeconds( m_World.GetStepTime() );
	EXPECT_EQ( m_World.GetIslands().size(), 2u );
}

TEST_F( IslandTests, OneThatMovesKeepsTheRestOfItsIslandAwake )
{
	PhysicsActor& first  = AddBox( Vec3( 0.0f, 0.5f, 0.0f ) );
	PhysicsActor& second = AddBox( Vec3( 0.0f, 1.5f, 0.0f ) );
	for( int i = 0; i < 60; ++i )
	{
		second.SetAngularVelocity( Vec3( 0.0f, 1.0f, 0.0f ) );
		RunSeconds( m_World.GetStepTime() );
	}
	EXPECT_FALSE( IsIslandAsleep( first ) );
	RunSeconds( 2.0f );
	EXPECT_TRUE( IsIslandAsleep( first ) );
}

TEST_F( IslandTests, AMovingPlatformJoinsNothingButKeepsWhatItCarriesAwake )
{
	constexpr float kSlowly  = 0.01f;
	PhysicsActor&   platform = AddObject( new_unique<BoxCollider>( Vec3( 4.0f, 0.5f, 2.0f ) ), RigidTransform( Vec3( 0.0f, 3.0f, 0.0f ), Quat::V_Identity ), 1.0f, BodyType::Kinematic );
	PhysicsActor&   left     = AddBox( Vec3( -2.0f, 4.0f, 0.0f ) );
	PhysicsActor&   right    = AddBox( Vec3( 2.0f, 4.0f, 0.0f ) );
	platform.SetLinearVelocity( Vec3( kSlowly, 0.0f, 0.0f ) );
	RunSeconds( 2.0f );
	EXPECT_EQ( m_World.GetIslands().size(), 2u );
	EXPECT_EQ( FindIsland( platform ), nullptr );
	EXPECT_FALSE( IsIslandAsleep( left ) );
	EXPECT_FALSE( IsIslandAsleep( right ) );

	platform.SetLinearVelocity( Vec3::V_Zero );
	RunSeconds( 1.0f );
	EXPECT_TRUE( IsIslandAsleep( left ) );
	EXPECT_TRUE( IsIslandAsleep( right ) );

	// Note: Also one that is placed every frame, which has no velocity
	for( int i = 0; i < 10; ++i )
	{
		platform.SetInterpolatedPose( RigidTransform( platform.GetPose().position + Vec3( 0.0f, 0.001f, 0.0f ), Quat::V_Identity ) );
		RunSeconds( m_World.GetStepTime() );
	}
	EXPECT_FALSE( IsIslandAsleep( left ) );
}

TEST_F( IslandTests, NothingInTheAirSleeps )
{
	// Note: Both stop for a moment, one at its highest point and the other at each end of its swing
	PhysicsActor& ball = AddObject( new_unique<SphereCollider>( 0.5f ), RigidTransform( Vec3( -5.0f, 1.0f, 0.0f ), Quat::V_Identity ) );
	PhysicsActor& bob  = AddObject( new_unique<SphereCollider>( 0.1f ), RigidTransform( Vec3( 5.5f, 3.0f, 0.0f ), Quat::V_Identity ) );
	AddJoint( MakeJointAt<BallJoint>( nullptr, &bob, RigidTransform( Vec3( 5.0f, 5.0f, 0.0f ), Quat::V_Identity ) ) );
	ball.SetLinearVelocity( Vec3( 0.0f, 10.0f, 0.0f ) );
	for( int i = 0; i < 110; ++i )
	{
		RunSeconds( m_World.GetStepTime() );
		EXPECT_FALSE( ball.IsAsleep() ) << i;
		EXPECT_FALSE( bob.IsAsleep() ) << i;
	}
}

TEST_F( IslandTests, TurningCountsAsMoving )
{
	// Note: The ends of a long one move faster than a ball's side does at the same turn
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& rod  = AddObject( new_unique<BoxCollider>( Vec3( 5.0f, 0.1f, 0.1f ) ), RigidTransform( Vec3( 0.0f, 5.0f, 0.0f ), Quat::V_Identity ) );
	PhysicsActor& ball = AddObject( new_unique<SphereCollider>( 0.1f ), RigidTransform( Vec3( 0.0f, 9.0f, 0.0f ), Quat::V_Identity ) );
	rod.SetAngularVelocity( Vec3( 0.0f, 0.1f, 0.0f ) );
	ball.SetAngularVelocity( Vec3( 0.0f, 0.1f, 0.0f ) );
	RunSeconds( 1.0f );
	EXPECT_FALSE( rod.IsAsleep() );
	EXPECT_TRUE( ball.IsAsleep() );
}

TEST_F( IslandTests, ARemovedBodyLeavesItsIsland )
{
	AddBox( Vec3( 0.0f, 0.5f, 0.0f ) );
	PhysicsActor& second = AddBox( Vec3( 0.0f, 1.5f, 0.0f ) );
	RunSeconds( 0.1f );
	ASSERT_NE( FindIsland( second ), nullptr );
	m_World.DestroyActor( m_Objects[0] );
	ASSERT_EQ( m_World.GetIslands().size(), 1u );
	EXPECT_EQ( GetActorsOf( m_World.GetIslands()[0] ), std::vector<PhysicsActor*>{ &second } );

	m_World.DestroyActor( m_Objects[1] );
	EXPECT_TRUE( m_World.GetIslands().empty() );
}

// Note: On the same floor, or one box each on the same platform, which each island has for itself and moves only once. A stack there
// touches in an order that depends on what else moves
TEST_F( IslandTests, EachStackDoesTheSameWithoutTheOther )
{
	for( const bool bPlatform : { false, true } )
	{
		std::vector<RigidTransform> together;
		std::vector<RigidTransform> alone;
		RigidTransform              platformPose;
		for( const u32 stacks : { 3u, 1u, 2u } )
		{
			// Note: From nothing, as what each one touches is found in the order of the trees
			m_Objects.clear();
			DestroyActors( m_World );
			m_World.Reset();
			SetUp();
			const float   height   = bPlatform ? 1.0f : 0.0f;
			PhysicsActor* platform = nullptr;
			if( bPlatform )
			{
				platform = &AddObject( new_unique<BoxCollider>( Vec3( 6.0f, 0.5f, 2.0f ) ), RigidTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity ), 1.0f, BodyType::Kinematic );
				platform->SetLinearVelocity( Vec3( 0.5f, 0.25f, 0.0f ) );
				platform->SetAngularVelocity( Vec3( 0.0f, 0.5f, 0.0f ) );
			}

			std::vector<PhysicsActor*> boxes;
			for( u32 i = 0; i < 6; ++i )
			{
				if( ( stacks & ( i < 3 ? 1u : 2u ) ) != 0 && ( !bPlatform || i % 3 == 0 ) )
				{
					boxes.push_back( &AddBox( Vec3( i < 3 ? -3.0f : 3.0f, height + 0.6f + 1.1f * static_cast<float>( i % 3 ), 0.0f ) ) );
				}
			}
			RunSeconds( 1.0f );

			std::vector<RigidTransform>& poses = stacks == 3 ? together : alone;
			for( const PhysicsActor* box : boxes )
			{
				poses.push_back( box->GetPose() );
			}
			if( bPlatform )
			{
				EXPECT_TRUE( IsClose( platform->GetPose().position, Vec3( 0.5f, 0.75f, 0.0f ), 1e-4f ) );
				EXPECT_TRUE( stacks == 3 || platform->GetPose() == platformPose );
				platformPose = platform->GetPose();
			}
		}
		EXPECT_EQ( together, alone );
	}
}
