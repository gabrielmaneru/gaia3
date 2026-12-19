#include "joints/jointTests.h"

#include <core/containers.h>
#include <math/mathHelpers.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/joints/ballJoint.h>
#include <physics/joints/springJoint.h>

#include <gtest/gtest.h>

#include <vector>

// Boxes of one meter on a floor whose top is at 0
class IslandTests : public JointTests
{
protected:
	void SetUp() override
	{
		m_Floor.SetPose( RigidTransform( Vec3( 0.0f, -0.5f, 0.0f ), Quat::V_Identity ) );
		m_World.AddCollider( &m_Floor );
	}
	void TearDown() override
	{
		RemoveObjects();
		m_World.RemoveCollider( &m_Floor );
	}

	RigidBody& AddBox( const Vec3& position, BodyType type = BodyType::Dynamic )
	{
		return AddObject( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ), RigidTransform( position, Quat::V_Identity ), 1.0f, type );
	}

	const Island* FindIsland( const RigidBody& body ) const
	{
		for( const Island& island : m_World.GetIslands() )
		{
			if( Contains( island.bodies, &body ) )
				return &island;
		}
		return nullptr;
	}

	// Note: False for one without an island
	bool IsIslandAsleep( const RigidBody& body ) const
	{
		const Island* island = FindIsland( body );
		return island != nullptr && island->bodies.front()->IsAsleep();
	}

	BoxCollider m_Floor = BoxCollider( Vec3( 20.0f, 0.5f, 20.0f ) );
};

TEST_F( IslandTests, EachStackOnTheSameFloorIsItsOwn )
{
	std::vector<RigidBody*> bodies;
	for( int i = 0; i < 6; ++i )
	{
		bodies.push_back( &AddBox( Vec3( i < 3 ? -3.0f : 3.0f, 0.5f + static_cast<float>( i % 3 ), 0.0f ) ) );
	}
	RunSeconds( 0.1f );
	ASSERT_EQ( m_World.GetIslands().size(), 2u );
	EXPECT_EQ( m_World.GetIslands()[0].bodies, std::vector<RigidBody*>( bodies.begin(), bodies.begin() + 3 ) );
	EXPECT_EQ( m_World.GetIslands()[1].bodies, std::vector<RigidBody*>( bodies.begin() + 3, bodies.end() ) );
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
	RigidBody& far = AddBox( Vec3( 6.0f, 0.5f, 0.0f ) );
	for( const float x : { 5.0f, 1.0f, 4.0f, 2.0f } )
	{
		AddBox( Vec3( x, 0.5f, 0.0f ) );
	}
	RunSeconds( m_World.GetStepTime() );
	EXPECT_EQ( m_World.GetIslands().size(), 2u );

	AddBox( Vec3( 3.0f, 0.5f, 0.0f ) );
	RunSeconds( m_World.GetStepTime() );
	ASSERT_EQ( m_World.GetIslands().size(), 1u );
	EXPECT_EQ( m_World.GetIslands()[0].bodies, m_World.GetBodies() );

	// Note: And two again without one of the middle
	far.Place( RigidTransform( Vec3( 12.0f, 0.5f, 0.0f ), Quat::V_Identity ) );
	RunSeconds( m_World.GetStepTime() );
	EXPECT_EQ( m_World.GetIslands().size(), 2u );
}

TEST_F( IslandTests, AJointMakesOneOfTwoThatDontTouch )
{
	RigidBody&  first  = AddBox( Vec3( -3.0f, 0.5f, 0.0f ) );
	RigidBody&  second = AddBox( Vec3( 3.0f, 0.5f, 0.0f ) );
	SpringJoint joint( &first, &second, first.GetCentroid(), second.GetCentroid() );
	m_World.AddJoint( &joint );
	RunSeconds( 1.0f );
	ASSERT_EQ( m_World.GetIslands().size(), 1u );
	EXPECT_TRUE( m_World.GetIslands()[0].bodies.front()->IsAsleep() );

	// Note: One joined to the world is still alone
	m_World.RemoveJoint( &joint );
	BallJoint toWorld( nullptr, &first, RigidTransform( first.GetCentroid(), Quat::V_Identity ) );
	m_World.AddJoint( &toWorld );
	RunSeconds( m_World.GetStepTime() );
	EXPECT_EQ( m_World.GetIslands().size(), 2u );
	m_World.RemoveJoint( &toWorld );
}

TEST_F( IslandTests, OneThatMovesKeepsTheRestOfItsIslandAwake )
{
	RigidBody& first  = AddBox( Vec3( 0.0f, 0.5f, 0.0f ) );
	RigidBody& second = AddBox( Vec3( 0.0f, 1.5f, 0.0f ) );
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
	RigidBody&      platform = AddObject( new_unique<BoxCollider>( Vec3( 4.0f, 0.5f, 2.0f ) ), RigidTransform( Vec3( 0.0f, 3.0f, 0.0f ), Quat::V_Identity ), 1.0f, BodyType::Kinematic );
	RigidBody&      left     = AddBox( Vec3( -2.0f, 4.0f, 0.0f ) );
	RigidBody&      right    = AddBox( Vec3( 2.0f, 4.0f, 0.0f ) );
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
		platform.Place( RigidTransform( platform.GetPose().position + Vec3( 0.0f, 0.001f, 0.0f ), Quat::V_Identity ) );
		RunSeconds( m_World.GetStepTime() );
	}
	EXPECT_FALSE( IsIslandAsleep( left ) );
}

TEST_F( IslandTests, NothingInTheAirSleeps )
{
	// Note: Both stop for a moment, one at its highest point and the other at each end of its swing
	RigidBody& ball = AddObject( new_unique<SphereCollider>( 0.5f ), RigidTransform( Vec3( -5.0f, 1.0f, 0.0f ), Quat::V_Identity ) );
	RigidBody& bob  = AddObject( new_unique<SphereCollider>( 0.1f ), RigidTransform( Vec3( 5.5f, 3.0f, 0.0f ), Quat::V_Identity ) );
	BallJoint  joint( nullptr, &bob, RigidTransform( Vec3( 5.0f, 5.0f, 0.0f ), Quat::V_Identity ) );
	m_World.AddJoint( &joint );
	ball.SetLinearVelocity( Vec3( 0.0f, 10.0f, 0.0f ) );
	for( int i = 0; i < 110; ++i )
	{
		RunSeconds( m_World.GetStepTime() );
		EXPECT_FALSE( ball.IsAsleep() ) << i;
		EXPECT_FALSE( bob.IsAsleep() ) << i;
	}

	// Note: Before their joints go
	RemoveObjects();
}

TEST_F( IslandTests, TurningCountsAsMoving )
{
	// Note: The ends of a long one move faster than a ball's side does at the same turn
	m_World.SetGravity( Vec3::V_Zero );
	RigidBody& rod  = AddObject( new_unique<BoxCollider>( Vec3( 5.0f, 0.1f, 0.1f ) ), RigidTransform( Vec3( 0.0f, 5.0f, 0.0f ), Quat::V_Identity ) );
	RigidBody& ball = AddObject( new_unique<SphereCollider>( 0.1f ), RigidTransform( Vec3( 0.0f, 9.0f, 0.0f ), Quat::V_Identity ) );
	rod.SetAngularVelocity( Vec3( 0.0f, 0.1f, 0.0f ) );
	ball.SetAngularVelocity( Vec3( 0.0f, 0.1f, 0.0f ) );
	RunSeconds( 1.0f );
	EXPECT_FALSE( rod.IsAsleep() );
	EXPECT_TRUE( ball.IsAsleep() );
}

TEST_F( IslandTests, ARemovedBodyLeavesItsIsland )
{
	AddBox( Vec3( 0.0f, 0.5f, 0.0f ) );
	RigidBody& second = AddBox( Vec3( 0.0f, 1.5f, 0.0f ) );
	RunSeconds( 0.1f );
	ASSERT_NE( FindIsland( second ), nullptr );
	m_World.RemoveCollider( m_Objects[0]->collider.get() );
	m_World.RemoveBody( &m_Objects[0]->body );
	ASSERT_EQ( m_World.GetIslands().size(), 1u );
	EXPECT_EQ( m_World.GetIslands()[0].bodies, std::vector<RigidBody*>{ &second } );

	m_World.RemoveCollider( m_Objects[1]->collider.get() );
	m_World.RemoveBody( &second );
	EXPECT_TRUE( m_World.GetIslands().empty() );
	m_Objects.clear();
}
