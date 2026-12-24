#include "testActors.h"

#include "joints/jointTests.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/hingeJoint.h>
#include <core/physics/joints/springJoint.h>
#include <core/utils/containers.h>

#include <gtest/gtest.h>

#include <functional>
#include <vector>

// Boxes of one meter, on a floor with its top at 0
class SleepingTests : public JointTests
{
protected:
	void SetUp() override
	{
		m_Floor = &AddActor( m_World, new_unique<BoxCollider>( Vec3( 20.0f, 0.5f, 20.0f ) ), RigidTransform( Vec3( 0.0f, -0.5f, 0.0f ), Quat::V_Identity ), BodyType::Static );
	}

	PhysicsActor& AddBox( const Vec3& position, BodyType type = BodyType::Dynamic )
	{
		return AddObject( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ), RigidTransform( position, Quat::V_Identity ), 1.0f, type );
	}

	// Note: The stack is already asleep
	std::vector<PhysicsActor*> AddStack( float x, int count )
	{
		std::vector<PhysicsActor*> stack;
		for( int i = 0; i < count; ++i )
		{
			stack.push_back( &AddBox( Vec3( x, 0.5f + static_cast<float>( i ), 0.0f ) ) );
		}
		RunSeconds( 2.0f );
		EXPECT_TRUE( AreAsleep( stack ) );
		return stack;
	}

	static bool AreAsleep( const std::vector<PhysicsActor*>& bodies )
	{
		for( const PhysicsActor* body : bodies )
		{
			if( !body->IsAsleep() )
				return false;
		}
		return true;
	}

	static bool AreAwake( const std::vector<PhysicsActor*>& bodies )
	{
		for( const PhysicsActor* body : bodies )
		{
			if( body->IsAsleep() )
				return false;
		}
		return true;
	}

	void Step() { m_World.Update( m_World.GetStepTime() ); }

	void RemoveObject( u64 index )
	{
		m_World.DestroyActor( m_Objects[index] );
		m_Objects.erase( m_Objects.begin() + static_cast<std::ptrdiff_t>( index ) );
	}

	PhysicsActor* m_Floor = nullptr;
};

TEST_F( SleepingTests, AStackSleepsExactlyStill )
{
	const std::vector<PhysicsActor*> stack = AddStack( 0.0f, 4 );
	std::vector<RigidTransform>      poses;
	for( const PhysicsActor* body : stack )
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
	const std::vector<PhysicsActor*> stack = AddStack( 0.0f, 6 );
	std::vector<Vec3>                places;
	for( const PhysicsActor* body : stack )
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
	const std::vector<PhysicsActor*> stack = AddStack( 0.0f, 3 );
	m_World.DestroyActor( m_Floor );
	RunSeconds( 1.0f );
	EXPECT_TRUE( AreAwake( stack ) );
	EXPECT_LT( stack[2]->GetCentroid().y, -1.0f );
}

TEST_F( SleepingTests, AStackFallsWhenTheFloorMovesAway )
{
	const std::vector<PhysicsActor*> stack = AddStack( 0.0f, 3 );

	// Note: Only moves the floor a bit, as a stack that falls from high can tumble when it lands
	m_Floor->SetInterpolatedPose( RigidTransform( Vec3( 0.0f, -0.7f, 0.0f ), Quat::V_Identity ) );
	RunSeconds( 3.0f );
	EXPECT_NEAR( stack[0]->GetCentroid().y, 0.3f, 0.02f );
	EXPECT_NEAR( stack[2]->GetCentroid().y, 2.3f, 0.04f );
	EXPECT_TRUE( AreAsleep( stack ) );
}

TEST_F( SleepingTests, AStackFallsWithoutItsLowestBox )
{
	// Note: The box under it is removed, or placed somewhere else
	for( const bool bRemoved : { true, false } )
	{
		RemoveObjects();
		const std::vector<PhysicsActor*> stack = AddStack( 0.0f, 3 );
		if( bRemoved )
		{
			RemoveObject( 0 );
		}
		else
		{
			stack[0]->SetInterpolatedPose( RigidTransform( Vec3( 8.0f, 0.5f, 0.0f ), Quat::V_Identity ) );
		}
		RunSeconds( 2.0f );
		EXPECT_NEAR( stack[1]->GetCentroid().y, 0.5f, 0.02f ) << bRemoved;
		EXPECT_NEAR( stack[2]->GetCentroid().y, 1.5f, 0.03f ) << bRemoved;
	}
}

// Note: Both boxes have been still for long enough, but the world hasn't put them to sleep yet
TEST_F( SleepingTests, LosingWhatIsUnderAtAnyMomentMakesItFall )
{
	for( int steps = 20; steps < 45; ++steps )
	{
		RemoveObjects();
		PhysicsActor& lower = AddBox( Vec3( 0.0f, 0.5f, 0.0f ) );
		PhysicsActor& upper = AddBox( Vec3( 0.0f, 1.5f, 0.0f ) );
		for( int i = 0; i < steps; ++i )
		{
			Step();
		}
		lower.SetInterpolatedPose( RigidTransform( Vec3( 8.0f, 0.5f, 0.0f ), Quat::V_Identity ) );
		RunSeconds( 2.0f );
		EXPECT_NEAR( upper.GetCentroid().y, 0.5f, 0.02f ) << steps;
	}
}

TEST_F( SleepingTests, OnlyTheStackThatIsHitWakes )
{
	const std::vector<PhysicsActor*> first  = AddStack( -4.0f, 3 );
	const std::vector<PhysicsActor*> second = AddStack( 4.0f, 3 );
	EXPECT_TRUE( AreAsleep( first ) );
	PhysicsActor& ball = AddObject( new_unique<SphereCollider>( 0.3f ), RigidTransform( Vec3( 4.0f, 2.5f, -3.0f ), Quat::V_Identity ) );
	ball.SetLinearVelocity( Vec3( 0.0f, 0.0f, 10.0f ) );
	RunSeconds( 0.4f );
	EXPECT_TRUE( AreAwake( second ) );
	EXPECT_TRUE( AreAsleep( first ) );
	EXPECT_GT( second[2]->GetCentroid().z, 0.05f );
}

TEST_F( SleepingTests, TwoThatAreJoinedWakeTogether )
{
	const std::vector<PhysicsActor*> first  = AddStack( -4.0f, 1 );
	const std::vector<PhysicsActor*> second = AddStack( 4.0f, 1 );
	AddJoint( MakeJointAt<SpringJoint>( first[0], second[0], first[0]->GetCentroid(), second[0]->GetCentroid() ) );
	EXPECT_TRUE( AreAwake( first ) );
	EXPECT_TRUE( AreAwake( second ) );
	RunSeconds( 1.0f );
	EXPECT_TRUE( AreAsleep( first ) );
	EXPECT_TRUE( AreAsleep( second ) );

	first[0]->ApplyImpulse( Vec3( 0.0f, 1.0f, 0.0f ) );
	Step();
	EXPECT_TRUE( AreAwake( second ) );
}

TEST_F( SleepingTests, WhatChangesABodyWakesIt )
{
	PhysicsActor& body = *AddStack( 0.0f, 1 )[0];
	const Vec3    side = body.GetCentroid() + Vec3::V_Right;

	// Note: The box and the floor would still touch with these flags, which are different from the ones they have
	CollisionFlags flags;
	flags.types = 3;
	CollisionFlags otherFlags;
	otherFlags.types = 5;

	const std::vector<std::function<void()>> changeFns = {
	    [&]() { body.ApplyImpulse( Vec3( 0.1f, 0.0f, 0.0f ) ); },
	    [&]() { body.ApplyImpulseAt( Vec3( 0.0f, 0.1f, 0.0f ), side ); },
	    [&]() { body.AddForce( Vec3( 0.1f, 0.0f, 0.0f ) ); },
	    [&]() { body.AddForceAt( Vec3( 0.0f, 0.1f, 0.0f ), side ); },
	    [&]() { body.AddTorque( Vec3( 0.0f, 0.1f, 0.0f ) ); },
	    [&]() { body.SetLinearVelocity( Vec3( 0.1f, 0.0f, 0.0f ) ); },
	    [&]() { body.SetAngularVelocity( Vec3( 0.0f, 0.1f, 0.0f ) ); },
	    [&]() { body.SetInterpolatedPose( body.GetInterpolatedPose() ); },
	    [&]() { body.SetLocalPose( RigidTransform::V_Identity ); },
	    [&]() { body.SetMass( 2.0f ); },
	    [&]() { body.SetLockedRotation( false, false, false ); },
	    [&]() { body.SetBodyType( BodyType::Dynamic ); },
	    [&]() { m_World.SetGravity( m_World.GetGravity() * Scalar( 0.99f ) ); },
	    [&]() { m_Objects[0]->SetCollider( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ) ); },
	    [&]() { body.SetFriction( 0.4f ); },
	    [&]() { body.SetRestitution( 0.1f ); },
	    [&]() { body.SetRollingFriction( 0.02f ); },
	    [&]() { body.SetCollisionFlags( flags ); },
	    [&]() { body.SetShapeFlags( 0, otherFlags ); },
	    [&]() { m_Floor->SetFriction( 0.4f ); },
	    [&]() { m_Floor->SetRestitution( 0.1f ); },
	    [&]() { m_Floor->SetRollingFriction( 0.02f ); },
	    [&]() { m_Floor->SetCollisionFlags( flags ); },
	    [&]() { m_Floor->SetShapeFlags( 0, otherFlags ); } };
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
	PhysicsActor& body  = *AddStack( 0.0f, 1 )[0];
	HingeJoint&   joint = AddJoint( MakeJointAt<HingeJoint>( nullptr, &body, RigidTransform( body.GetCentroid(), Quat::V_Identity ) ) );
	RunSeconds( 1.0f );
	ASSERT_TRUE( body.IsAsleep() );
	body.SetLinearVelocity( Vec3::V_Zero );
	body.SetAngularVelocity( Vec3::V_Zero );
	body.AddForce( Vec3::V_Zero );
	body.AddTorque( Vec3::V_Zero );
	body.ApplyImpulse( Vec3::V_Zero );
	for( PhysicsActor* actor : { &body, m_Floor } )
	{
		actor->SetFriction( actor->GetCollider().GetFriction() );
		actor->SetRestitution( actor->GetCollider().GetRestitution() );
		actor->SetRollingFriction( actor->GetCollider().GetRollingFriction() );
		actor->SetCollisionFlags( actor->GetCollider().GetCollisionFlags() );
		actor->SetShapeFlags( 0, actor->GetCollider().GetCollisionFlags() );
	}
	m_World.SetGravity( m_World.GetGravity() );
	joint.SetFriction( joint.GetFriction() );
	joint.SetMotor( joint.GetMotorSpeed(), joint.GetMotorTorque() );
	joint.SetRange( joint.GetLowestAngle(), joint.GetHighestAngle() );
	EXPECT_TRUE( body.IsAsleep() );
}

TEST_F( SleepingTests, WhatChangesAJointWakesItsBody )
{
	const std::vector<PhysicsActor*> boxes  = { AddStack( -4.0f, 1 )[0], AddStack( 0.0f, 1 )[0], AddStack( 4.0f, 1 )[0] };
	BallJoint&                       ball   = AddJoint( MakeJointAt<BallJoint>( nullptr, boxes[0], RigidTransform( boxes[0]->GetCentroid(), Quat::V_Identity ) ) );
	HingeJoint&                      hinge  = AddJoint( MakeJointAt<HingeJoint>( nullptr, boxes[1], RigidTransform( boxes[1]->GetCentroid(), Quat::V_Identity ) ) );
	SpringJoint&                     spring = AddJoint( MakeJointAt<SpringJoint>( nullptr, boxes[2], Vec3( 4.0f, 3.0f, 0.0f ), boxes[2]->GetCentroid() ) );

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
	    { 2, [&]() { RemoveJoint( spring ); } } };
	for( u64 i = 0; i < cases.size(); ++i )
	{
		RunSeconds( 4.0f );
		ASSERT_TRUE( boxes[cases[i].box]->IsAsleep() ) << i;
		cases[i].changeFn();
		EXPECT_FALSE( boxes[cases[i].box]->IsAsleep() ) << i;
	}
}

TEST_F( SleepingTests, ADoorAsleepOpensWithItsMotor )
{
	PhysicsActor& door  = AddObject( new_unique<BoxCollider>( Vec3( 0.5f, 1.0f, 0.05f ) ), RigidTransform( Vec3( 0.5f, 2.0f, 0.0f ), Quat::V_Identity ) );
	PhysicsActor& box   = *AddStack( 0.0f, 1 )[0];
	HingeJoint&   hinge = AddJoint( MakeJointAt<HingeJoint>( nullptr, &door, RigidTransform( Vec3( 0.0f, 2.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) ) );
	RunSeconds( 1.0f );
	ASSERT_TRUE( door.IsAsleep() );
	ASSERT_TRUE( box.IsAsleep() );
	hinge.SetMotor( 1.0f, 100.0f );
	RunSeconds( 1.0f );
	EXPECT_NEAR( hinge.GetAngle(), 1.0f, 0.05f );
}

TEST_F( SleepingTests, AKinematicOneWakesWhatItCarriesOnceItMoves )
{
	PhysicsActor& lift = AddObject( new_unique<BoxCollider>( Vec3( 2.0f, 0.5f, 2.0f ) ), RigidTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity ), 1.0f, BodyType::Kinematic );
	PhysicsActor& box  = AddBox( Vec3( 0.0f, 1.5f, 0.0f ) );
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

	// Note: The lift is placed somewhere else, without any velocity that says so
	lift.SetInterpolatedPose( RigidTransform( Vec3( 10.0f, 0.6f, 0.0f ), Quat::V_Identity ) );
	RunSeconds( 2.0f );
	EXPECT_NEAR( box.GetCentroid().y, 0.5f, 0.02f );
}

TEST_F( SleepingTests, AWallPutInsideOfOneAsleepPushesItOut )
{
	PhysicsActor& box = *AddStack( 0.0f, 1 )[0];
	AddActor( m_World, new_unique<BoxCollider>( Vec3( 0.5f, 2.0f, 2.0f ) ), RigidTransform( Vec3( 0.8f, 1.0f, 0.0f ), Quat::V_Identity ), BodyType::Static );
	RunSeconds( 2.0f );
	EXPECT_NEAR( box.GetCentroid().x, -0.2f, 0.03f );
}

TEST_F( SleepingTests, OneThatCantSleepKeepsTheOthersAwake )
{
	const std::vector<PhysicsActor*> stack = AddStack( 0.0f, 2 );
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
	EXPECT_EQ( hit.actor, m_Objects[1] );
	const RigidTransform between( Vec3( 0.0f, 1.0f, 0.0f ), Quat::V_Identity );
	EXPECT_EQ( m_World.Overlap( SphereCollider( 0.9f ), between ).size(), 2u );
}

// Note: Counts the collisions that a zone is told about
class SleepingZoneTests : public SleepingTests, public TestPhysicsEntity
{
protected:
	void OnCollisionStarted( PhysicsActor& other ) override { ++m_Started; }
	void OnCollisionEnded( PhysicsActor& other ) override { ++m_Ended; }

	PhysicsActor& AddZone()
	{
		CollisionFlags flags;
		flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
		unique<SphereCollider> collider = new_unique<SphereCollider>( 0.8f );
		collider->SetCollisionFlags( flags );
		PhysicsActor& zone = AddActor( m_World, std::move( collider ), RigidTransform( Vec3( 0.0f, 1.5f, 0.0f ), Quat::V_Identity ), BodyType::Static );
		zone.SetEntity( this );
		return zone;
	}

	int m_Started = 0;
	int m_Ended   = 0;
};

TEST_F( SleepingZoneTests, AZoneIsToldOnceHoweverLongTheySleep )
{
	AddZone();
	const std::vector<PhysicsActor*> stack = AddStack( 0.0f, 2 );
	EXPECT_EQ( m_Started, 2 );
	RunSeconds( 5.0f );
	stack[0]->WakeUp();
	RunSeconds( 2.0f );
	EXPECT_TRUE( AreAsleep( stack ) );
	EXPECT_EQ( m_Started, 2 );
	EXPECT_EQ( m_Ended, 0 );
	EXPECT_EQ( m_World.GetDetectedPairs().size(), 2u );

	stack[1]->SetInterpolatedPose( RigidTransform( Vec3( 8.0f, 0.5f, 0.0f ), Quat::V_Identity ) );
	Step();
	EXPECT_EQ( m_Ended, 1 );
}

TEST_F( SleepingZoneTests, AZoneFindsThoseAlreadyAsleep )
{
	AddStack( 0.0f, 2 );
	PhysicsActor& zone = AddZone();
	Step();
	EXPECT_EQ( m_Started, 2 );

	// Note: Also while the zone moves over other bodies
	AddStack( 5.0f, 1 );
	zone.SetInterpolatedPose( RigidTransform( Vec3( 5.0f, 1.0f, 0.0f ), Quat::V_Identity ) );
	Step();
	EXPECT_EQ( m_Started, 3 );
	EXPECT_EQ( m_Ended, 2 );
}

TEST_F( SleepingTests, TheSameFramesGiveTheSameResult )
{
	std::vector<RigidTransform> first;
	for( int run = 0; run < 2; ++run )
	{
		PhysicsWorld               world;
		std::vector<PhysicsActor*> bodies;
		AddActor( world, new_unique<BoxCollider>( Vec3( 20.0f, 0.5f, 20.0f ) ), RigidTransform(), BodyType::Static );
		for( int i = 0; i < 20; ++i )
		{
			const Vec3 place( static_cast<float>( i % 3 ) * 0.3f, 1.0f + static_cast<float>( i ) * 0.7f, 0.0f );
			bodies.push_back( &AddActor( world, new_unique<BoxCollider>( Vec3( 0.3f, 0.3f, 0.3f ) ), RigidTransform( place, Quat::V_Identity ) ) );
		}
		for( int i = 0; i < 900; ++i )
		{
			if( i == 700 )
			{
				bodies[0]->ApplyImpulse( Vec3( 5.0f, 5.0f, 0.0f ) );
			}
			world.Update( world.GetStepTime() );
		}
		for( u64 i = 0; i < bodies.size(); ++i )
		{
			if( run == 0 )
			{
				first.push_back( bodies[i]->GetPose() );
			}
			EXPECT_TRUE( bodies[i]->GetPose() == first[i] ) << i;
		}
	}
}
