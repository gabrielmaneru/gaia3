#include "joints/jointTests.h"

#include <core/containers.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/joints/ballJoint.h>
#include <physics/joints/hingeJoint.h>
#include <physics/joints/springJoint.h>

#include <gtest/gtest.h>

#include <functional>
#include <vector>

// Boxes of one meter on a floor whose top is at 0
class SleepingTests : public JointTests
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
		if( m_bFloor )
		{
			m_World.RemoveCollider( &m_Floor );
		}
	}

	RigidBody& AddBox( const Vec3& position, BodyType type = BodyType::Dynamic )
	{
		return AddObject( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ), RigidTransform( position, Quat::V_Identity ), 1.0f, type );
	}

	// Note: Already asleep
	std::vector<RigidBody*> AddStack( float x, int count )
	{
		std::vector<RigidBody*> stack;
		for( int i = 0; i < count; ++i )
		{
			stack.push_back( &AddBox( Vec3( x, 0.5f + static_cast<float>( i ), 0.0f ) ) );
		}
		RunSeconds( 2.0f );
		EXPECT_TRUE( AreAsleep( stack ) );
		return stack;
	}

	static bool AreAsleep( const std::vector<RigidBody*>& bodies )
	{
		for( const RigidBody* body : bodies )
		{
			if( !body->IsAsleep() )
				return false;
		}
		return true;
	}

	static bool AreAwake( const std::vector<RigidBody*>& bodies )
	{
		for( const RigidBody* body : bodies )
		{
			if( body->IsAsleep() )
				return false;
		}
		return true;
	}

	void Step() { m_World.Update( m_World.GetStepTime() ); }

	void RemoveObject( u64 index )
	{
		m_World.RemoveCollider( m_Objects[index]->collider.get() );
		m_World.RemoveBody( &m_Objects[index]->body );
		m_Objects.erase( m_Objects.begin() + static_cast<std::ptrdiff_t>( index ) );
	}

	BoxCollider m_Floor  = BoxCollider( Vec3( 20.0f, 0.5f, 20.0f ) );
	bool        m_bFloor = true;
};

TEST_F( SleepingTests, AStackSleepsExactlyStill )
{
	const std::vector<RigidBody*> stack = AddStack( 0.0f, 4 );
	std::vector<RigidTransform>   poses;
	for( const RigidBody* body : stack )
	{
		EXPECT_TRUE( body->GetLinearVelocity() == Vec3::V_Zero );
		EXPECT_TRUE( body->GetAngularVelocity() == Vec3::V_Zero );
		EXPECT_TRUE( body->GetInterpolatedPose() == body->GetPose() );
		poses.push_back( body->GetPose() );
	}
	const u64 contactCount = m_World.GetContacts().size();
	EXPECT_EQ( contactCount, 4u );
	EXPECT_EQ( m_World.GetPairs().size(), 4u );

	RunSeconds( 60.0f );
	EXPECT_TRUE( AreAsleep( stack ) );
	EXPECT_EQ( m_World.GetContacts().size(), contactCount );
	EXPECT_EQ( m_World.GetPairs().size(), contactCount );
	EXPECT_EQ( m_World.GetMovingTree().GetLeafCount(), 0u );
	for( u64 i = 0; i < stack.size(); ++i )
	{
		EXPECT_TRUE( stack[i]->GetPose() == poses[i] );
	}
}

TEST_F( SleepingTests, AStackThatWakesDoesntJump )
{
	const std::vector<RigidBody*> stack = AddStack( 0.0f, 6 );
	std::vector<Vec3>             places;
	for( const RigidBody* body : stack )
	{
		places.push_back( body->GetCentroid() );
	}
	stack[2]->WakeUp();
	for( int i = 0; i < 29; ++i )
	{
		Step();
		EXPECT_TRUE( AreAwake( stack ) );
		for( u64 k = 0; k < stack.size(); ++k )
		{
			EXPECT_LT( stack[k]->GetLinearVelocity().Length(), 0.01f );
			EXPECT_TRUE( IsClose( stack[k]->GetCentroid(), places[k], 1e-3f ) );
		}
	}
	RunSeconds( 0.1f );
	EXPECT_TRUE( AreAsleep( stack ) );
}

TEST_F( SleepingTests, AStackFallsWithoutTheFloor )
{
	const std::vector<RigidBody*> stack = AddStack( 0.0f, 3 );
	m_World.RemoveCollider( &m_Floor );
	m_bFloor = false;
	RunSeconds( 1.0f );
	EXPECT_TRUE( AreAwake( stack ) );
	EXPECT_LT( stack[2]->GetCentroid().y, -1.0f );
}

TEST_F( SleepingTests, AStackFallsWhenTheFloorMovesAway )
{
	const std::vector<RigidBody*> stack = AddStack( 0.0f, 3 );
	m_Floor.SetPose( RigidTransform( Vec3( 0.0f, -2.5f, 0.0f ), Quat::V_Identity ) );
	m_World.UpdateCollider( &m_Floor );
	RunSeconds( 3.0f );
	EXPECT_NEAR( stack[0]->GetCentroid().y, -1.5f, 0.02f );
	EXPECT_NEAR( stack[2]->GetCentroid().y, 0.5f, 0.04f );
	EXPECT_TRUE( AreAsleep( stack ) );
}

TEST_F( SleepingTests, AStackFallsWithoutItsLowestBox )
{
	// Note: Taken away, and put somewhere else
	for( const bool bRemoved : { true, false } )
	{
		RemoveObjects();
		const std::vector<RigidBody*> stack = AddStack( 0.0f, 3 );
		if( bRemoved )
		{
			RemoveObject( 0 );
		}
		else
		{
			stack[0]->Place( RigidTransform( Vec3( 8.0f, 0.5f, 0.0f ), Quat::V_Identity ) );
		}
		RunSeconds( 2.0f );
		EXPECT_NEAR( stack[1]->GetCentroid().y, 0.5f, 0.02f ) << bRemoved;
		EXPECT_NEAR( stack[2]->GetCentroid().y, 1.5f, 0.03f ) << bRemoved;
	}
}

// Note: When both have been still for long enough, but the world hasn't put them to sleep yet
TEST_F( SleepingTests, LosingWhatIsUnderAtAnyMomentMakesItFall )
{
	for( int steps = 20; steps < 45; ++steps )
	{
		RemoveObjects();
		RigidBody& lower = AddBox( Vec3( 0.0f, 0.5f, 0.0f ) );
		RigidBody& upper = AddBox( Vec3( 0.0f, 1.5f, 0.0f ) );
		for( int i = 0; i < steps; ++i )
		{
			Step();
		}
		lower.Place( RigidTransform( Vec3( 8.0f, 0.5f, 0.0f ), Quat::V_Identity ) );
		RunSeconds( 2.0f );
		EXPECT_NEAR( upper.GetCentroid().y, 0.5f, 0.02f ) << steps;
	}
}

TEST_F( SleepingTests, OnlyTheStackThatIsHitWakes )
{
	const std::vector<RigidBody*> first  = AddStack( -4.0f, 3 );
	const std::vector<RigidBody*> second = AddStack( 4.0f, 3 );
	EXPECT_TRUE( AreAsleep( first ) );
	RigidBody& ball = AddObject( new_unique<SphereCollider>( 0.3f ), RigidTransform( Vec3( 4.0f, 2.5f, -3.0f ), Quat::V_Identity ) );
	ball.SetLinearVelocity( Vec3( 0.0f, 0.0f, 10.0f ) );
	RunSeconds( 0.4f );
	EXPECT_TRUE( AreAwake( second ) );
	EXPECT_TRUE( AreAsleep( first ) );
	EXPECT_GT( second[2]->GetCentroid().z, 0.05f );
}

TEST_F( SleepingTests, TwoThatAreJoinedWakeTogether )
{
	const std::vector<RigidBody*> first  = AddStack( -4.0f, 1 );
	const std::vector<RigidBody*> second = AddStack( 4.0f, 1 );
	SpringJoint                   joint( first[0], second[0], first[0]->GetCentroid(), second[0]->GetCentroid() );
	m_World.AddJoint( &joint );
	EXPECT_TRUE( AreAwake( first ) );
	EXPECT_TRUE( AreAwake( second ) );
	RunSeconds( 1.0f );
	EXPECT_TRUE( AreAsleep( first ) );
	EXPECT_TRUE( AreAsleep( second ) );

	first[0]->ApplyImpulse( Vec3( 0.0f, 1.0f, 0.0f ) );
	Step();
	EXPECT_TRUE( AreAwake( second ) );

	// Note: Before their joints go
	RemoveObjects();
}

TEST_F( SleepingTests, WhatChangesABodyWakesIt )
{
	RigidBody&           body       = *AddStack( 0.0f, 1 )[0];
	const MassProperties properties = m_Objects[0]->collider->GetMassProperties();
	const Vec3           side       = body.GetCentroid() + Vec3::V_Right;

	const std::vector<std::function<void()>> changeFns = {
	    [&]() { body.ApplyImpulse( Vec3( 0.1f, 0.0f, 0.0f ) ); },
	    [&]() { body.ApplyImpulseAt( Vec3( 0.0f, 0.1f, 0.0f ), side ); },
	    [&]() { body.AddForce( Vec3( 0.1f, 0.0f, 0.0f ) ); },
	    [&]() { body.AddForceAt( Vec3( 0.0f, 0.1f, 0.0f ), side ); },
	    [&]() { body.AddTorque( Vec3( 0.0f, 0.1f, 0.0f ) ); },
	    [&]() { body.SetLinearVelocity( Vec3( 0.1f, 0.0f, 0.0f ) ); },
	    [&]() { body.SetAngularVelocity( Vec3( 0.0f, 0.1f, 0.0f ) ); },
	    [&]() { body.Place( body.GetInterpolatedPose() ); },
	    [&]() { body.MovePose( RigidTransform::V_Identity ); },
	    [&]() { body.SetMassProperties( 2.0f, properties ); },
	    [&]() { body.SetLockedRotation( false, false, false ); },
	    [&]() { body.SetType( BodyType::Dynamic ); },
	    [&]() { m_World.SetGravity( m_World.GetGravity() * Scalar( 0.99f ) ); },
	    [&]() { m_World.UpdateCollider( m_Objects[0]->collider.get() ); },
	    [&]() { m_World.WakeAround( *m_Objects[0]->collider ); },
	    [&]() { m_World.WakeAround( m_Floor ); } };
	for( u64 i = 0; i < changeFns.size(); ++i )
	{
		ASSERT_TRUE( body.IsAsleep() ) << i;
		changeFns[i]();
		EXPECT_FALSE( body.IsAsleep() ) << i;
		Step();
		EXPECT_FALSE( body.IsAsleep() ) << i;
		RunSeconds( 3.0f );
	}
}

TEST_F( SleepingTests, TheSameValuesAgainDontWakeIt )
{
	RigidBody& body = *AddStack( 0.0f, 1 )[0];
	HingeJoint joint( nullptr, &body, RigidTransform( body.GetCentroid(), Quat::V_Identity ) );
	m_World.AddJoint( &joint );
	RunSeconds( 1.0f );
	ASSERT_TRUE( body.IsAsleep() );
	body.SetLinearVelocity( Vec3::V_Zero );
	body.SetAngularVelocity( Vec3::V_Zero );
	body.AddForce( Vec3::V_Zero );
	body.AddTorque( Vec3::V_Zero );
	body.ApplyImpulse( Vec3::V_Zero );
	m_World.SetGravity( m_World.GetGravity() );
	joint.SetFriction( joint.GetFriction() );
	joint.SetMotor( joint.GetMotorSpeed(), joint.GetMotorTorque() );
	joint.SetRange( joint.GetLowestAngle(), joint.GetHighestAngle() );
	EXPECT_TRUE( body.IsAsleep() );

	// Note: Before their joints go
	RemoveObjects();
}

TEST_F( SleepingTests, WhatChangesAJointWakesItsBody )
{
	const std::vector<RigidBody*> boxes = { AddStack( -4.0f, 1 )[0], AddStack( 0.0f, 1 )[0], AddStack( 4.0f, 1 )[0] };
	BallJoint                     ball( nullptr, boxes[0], RigidTransform( boxes[0]->GetCentroid(), Quat::V_Identity ) );
	HingeJoint                    hinge( nullptr, boxes[1], RigidTransform( boxes[1]->GetCentroid(), Quat::V_Identity ) );
	SpringJoint                   spring( nullptr, boxes[2], Vec3( 4.0f, 3.0f, 0.0f ), boxes[2]->GetCentroid() );
	m_World.AddJoint( &ball );
	m_World.AddJoint( &hinge );
	m_World.AddJoint( &spring );

	struct Case
	{
		u64                   box;
		std::function<void()> changeFn;
	};
	const std::vector<Case> cases = {
	    { 0, [&]() { ball.SetCone( 1.0f ); } },
	    { 0, [&]() { ball.SetTwist( -1.0f, 1.0f ); } },
	    { 0, [&]() { ball.SetFriction( 1.0f ); } },
	    { 0, [&]() { ball.SetBodiesCollide( true ); } },
	    { 0, [&]() { ball.SetFirstFrame( RigidTransform( ball.GetFirstFrame().position + Vec3( 0.0f, 0.01f, 0.0f ), Quat::V_Identity ) ); } },
	    { 1, [&]() { hinge.SetRange( -1.0f, 1.0f ); } },
	    { 1, [&]() { hinge.SetMotor( 0.0f, 1.0f ); } },
	    { 2, [&]() { spring.SetLength( spring.GetLength() + 0.01f ); } },
	    { 2, [&]() { spring.SetSpring( 3.0f, 1.0f ); } },
	    { 2, [&]() { spring.SetRange( 0.1f, 10.0f ); } },
	    { 2, [&]() { m_World.RemoveJoint( &spring ); } } };
	for( u64 i = 0; i < cases.size(); ++i )
	{
		RunSeconds( 4.0f );
		ASSERT_TRUE( boxes[cases[i].box]->IsAsleep() ) << i;
		cases[i].changeFn();
		EXPECT_FALSE( boxes[cases[i].box]->IsAsleep() ) << i;
	}

	// Note: Before their joints go
	RemoveObjects();
}

TEST_F( SleepingTests, ADoorAsleepOpensWithItsMotor )
{
	RigidBody& door = AddObject( new_unique<BoxCollider>( Vec3( 0.5f, 1.0f, 0.05f ) ), RigidTransform( Vec3( 0.5f, 2.0f, 0.0f ), Quat::V_Identity ) );
	RigidBody& box  = *AddStack( 0.0f, 1 )[0];
	HingeJoint hinge( nullptr, &door, RigidTransform( Vec3( 0.0f, 2.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) );
	m_World.AddJoint( &hinge );
	RunSeconds( 1.0f );
	ASSERT_TRUE( door.IsAsleep() );
	ASSERT_TRUE( box.IsAsleep() );
	hinge.SetMotor( 1.0f, 100.0f );
	RunSeconds( 1.0f );
	EXPECT_NEAR( hinge.GetAngle(), 1.0f, 0.05f );

	// Note: Before their joints go
	RemoveObjects();
}

TEST_F( SleepingTests, AKinematicOneWakesWhatItCarriesOnceItMoves )
{
	RigidBody& lift = AddObject( new_unique<BoxCollider>( Vec3( 2.0f, 0.5f, 2.0f ) ), RigidTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity ), 1.0f, BodyType::Kinematic );
	RigidBody& box  = AddBox( Vec3( 0.0f, 1.5f, 0.0f ) );
	RunSeconds( 2.0f );
	ASSERT_TRUE( lift.IsAsleep() );
	ASSERT_TRUE( box.IsAsleep() );

	// Note: Slower than what counts as still
	lift.SetLinearVelocity( Vec3( 0.0f, 0.02f, 0.0f ) );
	RunSeconds( 5.0f );
	EXPECT_FALSE( box.IsAsleep() );
	EXPECT_NEAR( box.GetCentroid().y, 1.6f, 0.01f );

	lift.SetLinearVelocity( Vec3::V_Zero );
	RunSeconds( 2.0f );
	EXPECT_TRUE( lift.IsAsleep() );
	EXPECT_TRUE( box.IsAsleep() );

	// Note: Gone at once, as no velocity says
	lift.Place( RigidTransform( Vec3( 10.0f, 0.6f, 0.0f ), Quat::V_Identity ) );
	RunSeconds( 2.0f );
	EXPECT_NEAR( box.GetCentroid().y, 0.5f, 0.02f );
}

TEST_F( SleepingTests, AWallPutInsideOfOneAsleepPushesItOut )
{
	RigidBody&  box = *AddStack( 0.0f, 1 )[0];
	BoxCollider wall( Vec3( 0.5f, 2.0f, 2.0f ) );
	wall.SetPose( RigidTransform( Vec3( 0.8f, 1.0f, 0.0f ), Quat::V_Identity ) );
	m_World.AddCollider( &wall );
	RunSeconds( 2.0f );
	EXPECT_NEAR( box.GetCentroid().x, -0.2f, 0.03f );
	m_World.RemoveCollider( &wall );
}

TEST_F( SleepingTests, IgnoringAPairLetsTheUpperFall )
{
	const std::vector<RigidBody*> stack = AddStack( 0.0f, 2 );
	m_World.IgnorePair( stack[0], stack[1] );
	RunSeconds( 2.0f );
	EXPECT_NEAR( stack[1]->GetCentroid().y, 0.5f, 0.02f );
}

TEST_F( SleepingTests, OneThatCantSleepKeepsTheOthersAwake )
{
	const std::vector<RigidBody*> stack = AddStack( 0.0f, 2 );
	stack[0]->SetCanSleep( false );
	RunSeconds( 3.0f );
	EXPECT_TRUE( AreAwake( stack ) );
	stack[0]->SetCanSleep( true );
	RunSeconds( 1.0f );
	EXPECT_TRUE( AreAsleep( stack ) );

	m_World.SetCanSleep( false );
	RunSeconds( 3.0f );
	EXPECT_TRUE( AreAwake( stack ) );
}

TEST_F( SleepingTests, QueriesFindThoseAsleep )
{
	AddStack( 0.0f, 2 );
	QueryHit hit;
	ASSERT_TRUE( m_World.Raycast( Ray( Vec3( 0.0f, 10.0f, 0.0f ), Vec3::V_Down ), 100.0f, hit ) );
	EXPECT_EQ( hit.collider, m_Objects[1]->collider.get() );
	SphereCollider zone( 0.9f );
	zone.SetPose( RigidTransform( Vec3( 0.0f, 1.0f, 0.0f ), Quat::V_Identity ) );
	EXPECT_EQ( m_World.Overlap( zone ).size(), 2u );
}

// Note: Counts what a zone is told
class SleepingZoneTests : public SleepingTests, public ColliderListener
{
protected:
	void OnCollisionStarted( Collider& collider, Collider& other ) override { ++m_Started; }
	void OnCollisionEnded( Collider& collider, Collider& other ) override { ++m_Ended; }

	void SetUp() override
	{
		SleepingTests::SetUp();
		CollisionFlags flags;
		flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
		m_Zone.SetCollisionFlags( flags );
		m_Zone.SetPose( RigidTransform( Vec3( 0.0f, 1.5f, 0.0f ), Quat::V_Identity ) );
		m_Zone.SetListener( this );
	}

	SphereCollider m_Zone    = SphereCollider( 0.8f );
	int            m_Started = 0;
	int            m_Ended   = 0;
};

TEST_F( SleepingZoneTests, AZoneIsToldOnceHoweverLongTheySleep )
{
	m_World.AddCollider( &m_Zone );
	const std::vector<RigidBody*> stack = AddStack( 0.0f, 2 );
	EXPECT_EQ( m_Started, 2 );
	RunSeconds( 5.0f );
	stack[0]->WakeUp();
	RunSeconds( 2.0f );
	EXPECT_TRUE( AreAsleep( stack ) );
	EXPECT_EQ( m_Started, 2 );
	EXPECT_EQ( m_Ended, 0 );
	EXPECT_EQ( m_World.GetDetectedPairs().size(), 2u );

	stack[1]->Place( RigidTransform( Vec3( 8.0f, 0.5f, 0.0f ), Quat::V_Identity ) );
	Step();
	EXPECT_EQ( m_Ended, 1 );
	m_World.RemoveCollider( &m_Zone );
}

TEST_F( SleepingZoneTests, AZoneFindsThoseAlreadyAsleep )
{
	AddStack( 0.0f, 2 );
	m_World.AddCollider( &m_Zone );
	Step();
	EXPECT_EQ( m_Started, 2 );

	// Note: And as it moves over others
	AddStack( 5.0f, 1 );
	m_Zone.SetPose( RigidTransform( Vec3( 5.0f, 1.0f, 0.0f ), Quat::V_Identity ) );
	m_World.UpdateCollider( &m_Zone );
	Step();
	EXPECT_EQ( m_Started, 3 );
	EXPECT_EQ( m_Ended, 2 );
	m_World.RemoveCollider( &m_Zone );
}

TEST_F( SleepingTests, TheSameFramesGiveTheSameResult )
{
	std::vector<RigidTransform> first;
	for( int run = 0; run < 2; ++run )
	{
		PhysicsWorld                world;
		BoxCollider                 floor( Vec3( 20.0f, 0.5f, 20.0f ) );
		std::vector<unique<Object>> objects;
		world.AddCollider( &floor );
		for( int i = 0; i < 20; ++i )
		{
			Object& object  = *objects.emplace_back( new_unique<Object>() );
			object.collider = new_unique<BoxCollider>( Vec3( 0.3f, 0.3f, 0.3f ) );
			object.collider->SetBody( &object.body );
			object.body.SetMassProperties( 1.0f, object.collider->GetMassProperties() );
			object.body.Place( RigidTransform( Vec3( static_cast<float>( i % 3 ) * 0.3f, 1.0f + static_cast<float>( i ) * 0.7f, 0.0f ), Quat::V_Identity ) );
			world.AddBody( &object.body );
			world.AddCollider( object.collider.get() );
		}
		for( int i = 0; i < 900; ++i )
		{
			if( i == 700 )
			{
				objects[0]->body.ApplyImpulse( Vec3( 5.0f, 5.0f, 0.0f ) );
			}
			world.Update( world.GetStepTime() );
		}
		for( u64 i = 0; i < objects.size(); ++i )
		{
			if( run == 0 )
			{
				first.push_back( objects[i]->body.GetPose() );
			}
			EXPECT_TRUE( objects[i]->body.GetPose() == first[i] ) << i;
			world.RemoveCollider( objects[i]->collider.get() );
			world.RemoveBody( &objects[i]->body );
		}
		world.RemoveCollider( &floor );
	}
}
