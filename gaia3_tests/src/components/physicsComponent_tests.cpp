#include "testHelpers.h"

#include <app/components/physicsComponent.h>
#include <app/scene/level.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/collider/sphereCollider.h>

#include <gtest/gtest.h>

#include <functional>
#include <math.h>
#include <vector>

namespace
{
// Keeps a list of the collisions that its entity is told about
class ZoneComponent : public Component
{
	RTTI_DECLARE_COMP( ZoneComponent, Component )
public:
	void OnAddComponent() override
	{
		Subscribe( GetOwner(), &ZoneComponent::OnCollisionStarted );
		Subscribe( GetOwner(), &ZoneComponent::OnCollisionEnded );
	}

	void OnCollisionStarted( const CollisionStarted& event )
	{
		started.push_back( event.entityId );
		if( onStartedFn )
		{
			onStartedFn();
		}
	}
	void OnCollisionEnded( const CollisionEnded& event ) { ended.push_back( event.entityId ); }

	std::vector<u64>      started;
	std::vector<u64>      ended;
	std::function<void()> onStartedFn;
};

RTTI_DEFINE_COMP( ZoneComponent )

// A component that derives from PhysicsComponent and saves one more property
class WheeledComponent : public PhysicsComponent
{
	RTTI_DECLARE_COMP( WheeledComponent, PhysicsComponent )
public:
	int m_WheelCount = 4;
};

RTTI_DEFINE_COMP( WheeledComponent, RTTI_PROPERTY( m_WheelCount ) )

// Note: Flags that detect everything and don't push anything
CollisionFlags MakeDetectFlags()
{
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	return flags;
}

class PhysicsComponentTests : public testing::Test
{
protected:
	void SetUp() override { m_Entity = m_Level.CreateEntity( "Body" ); }

	static shared<PhysicsComponent> Add( Entity* entity, BodyType type = BodyType::Dynamic )
	{
		shared<PhysicsComponent> physics = entity->AddComponent<PhysicsComponent>();
		physics->SetBodyType( type );
		return physics;
	}

	void Step() { m_Level.Update( m_Level.GetPhysicsWorld().GetStepTime() ); }

	Level   m_Level;
	Entity* m_Entity = nullptr;
};
} // namespace

TEST_F( PhysicsComponentTests, FallsWithItsEntityWhileTheGameAdvances )
{
	m_Entity->SetScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	shared<PhysicsComponent> body = Add( m_Entity );
	m_Level.Editor_Update( 1.0f );
	EXPECT_TRUE( m_Entity->GetPosition() == Vec3::V_Zero );

	Step();
	Step();
	EXPECT_LT( m_Entity->GetPosition().y, 0.0f );
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), body->GetOwner()->GetActor()->GetInterpolatedBodyPose( 0 ).position, 1e-6f ) );
	EXPECT_TRUE( m_Entity->GetScale() == Vec3( 2.0f, 2.0f, 2.0f ) );
}

TEST_F( PhysicsComponentTests, TheBodyFollowsItsEntityMovedByTheGame )
{
	shared<PhysicsComponent> physics = Add( m_Entity );
	physics->SetLocalPose( RigidTransform( Vec3( 1.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	physics->GetOwner()->GetActor()->SetLinearVelocity( Vec3( 0.0f, 0.0f, 4.0f ) );

	const Quat turned = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) );
	m_Entity->SetPosition( Vec3( 0.0f, 10.0f, 0.0f ) );
	m_Entity->SetRotation( turned );

	EXPECT_TRUE( IsClose( physics->GetOwner()->GetActor()->GetCentroid(), Vec3( 0.0f, 11.0f, 0.0f ), 1e-5f ) );
	EXPECT_NEAR( physics->GetOwner()->GetActor()->GetBodyPose( 0 ).rotation.Dot( turned ), 1.0f, 1e-5f );
	EXPECT_TRUE( physics->GetOwner()->GetActor()->GetLinearVelocity() == Vec3( 0.0f, 0.0f, 4.0f ) );
}

// Note: The body turns around the center of the collider, so the entity moves around that center
TEST_F( PhysicsComponentTests, TurnsAroundItsCollidersCenter )
{
	shared<PhysicsComponent> body = Add( m_Entity, BodyType::Kinematic );
	body->SetLocalPose( RigidTransform( Vec3( 1.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	body->GetOwner()->GetActor()->SetAngularVelocity( Vec3( 0.0f, 0.0f, ToRadians( 180.0f ) ) );

	// Note: One more step, as the entity is drawn one step behind
	for( int i = 0; i < 61; ++i )
	{
		Step();
	}
	EXPECT_TRUE( IsClose( body->GetOwner()->GetActor()->GetCentroid(), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), Vec3( 2.0f, 0.0f, 0.0f ), 1e-3f ) );
}

TEST_F( PhysicsComponentTests, MovingItsColliderDoesntMoveOrPushIt )
{
	m_Level.GetPhysicsWorld().SetGravity( Vec3::V_Zero );
	shared<PhysicsComponent> body = Add( m_Entity );
	m_Entity->SetPosition( Vec3( 1.0f, 2.0f, 3.0f ) );
	body->SetInitialLinearVelocity( Vec3::V_Right );
	body->SetInitialAngularVelocity( Vec3( 0.0f, 0.0f, 2.0f ) );
	for( int i = 0; i < 10; ++i )
	{
		Step();
	}

	const Vec3 point( 4.0f, 5.0f, 6.0f );
	const Vec3 velocity = body->GetOwner()->GetActor()->GetVelocityAt( point );
	const Vec3 position = m_Entity->GetPosition();
	body->SetLocalPose( RigidTransform( Vec3( 0.0f, 2.0f, 0.0f ), Quat::V_Identity ) );
	EXPECT_TRUE( m_Entity->GetPosition() == position );
	EXPECT_TRUE( IsClose( body->GetOwner()->GetActor()->GetVelocityAt( point ), velocity, 1e-5f ) );
	EXPECT_TRUE( body->GetOwner()->GetActor()->GetCentroid() == body->GetOwner()->GetActor()->GetBodyPose( 0 ).position );

	// Note: Starts at the body, which is ahead of its entity, so one step later it is at the same place as without the change
	const RigidTransform entityPose = body->GetOwner()->GetActor()->GetBodyPose( 0 ) * Inverse( body->GetLocalPose() );
	body->SetLocalPose( RigidTransform( Vec3( 0.0f, 2.0f, 0.0f ), GetQuatFromEuler( Vec3( 20.0f, 40.0f, 60.0f ) ) ) );
	EXPECT_TRUE( m_Entity->GetPosition() == position );
	EXPECT_TRUE( IsClose( body->GetOwner()->GetActor()->GetVelocityAt( point ), velocity, 1e-5f ) );
	const RigidTransform turned = body->GetOwner()->GetActor()->GetBodyPose( 0 ) * Inverse( body->GetLocalPose() );
	EXPECT_TRUE( IsClose( turned.position, entityPose.position, 1e-5f ) );
	EXPECT_NEAR( fabsf( turned.rotation.Dot( entityPose.rotation ) ), 1.0f, 1e-5f );
}

// Note: The place of the collider in its entity doesn't change during the simulation
TEST_F( PhysicsComponentTests, ALeaningColliderLeavesItsEntityUpright )
{
	m_Entity->SetPosition( Vec3( 3.0f, 5.0f, 1.0f ) );
	shared<PhysicsComponent> body = Add( m_Entity );
	body->Editor_SetCapsule( 0.3f, 1.8f );
	body->SetLocalPose( RigidTransform( Vec3( 0.0f, 0.9f, 0.0f ), GetQuatFromEuler( Vec3( 30.0f, 0.0f, 0.0f ) ) ) );
	const Quat leans = GetQuatFromEuler( Vec3( 30.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( body->GetOwner()->GetActor()->GetCentroid(), Vec3( 3.0f, 5.9f, 1.0f ), 1e-5f ) );
	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	EXPECT_LT( m_Entity->GetPosition().y, 4.5f );
	EXPECT_NEAR( fabsf( m_Entity->GetRotation().Dot( Quat::V_Identity ) ), 1.0f, 1e-6f );
	EXPECT_NEAR( fabsf( body->GetOwner()->GetActor()->GetBodyPose( 0 ).rotation.Dot( leans ) ), 1.0f, 1e-6f );

	// Note: When the body turns, the entity turns around the middle of the capsule
	body->GetOwner()->GetActor()->SetAngularVelocity( Vec3( 0.0f, 2.0f, 0.0f ) );
	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	const RigidTransform expected = body->GetOwner()->GetActor()->GetInterpolatedBodyPose( 0 ) * Inverse( body->GetLocalPose() );
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), expected.position, 1e-5f ) );
	EXPECT_LT( fabsf( m_Entity->GetRotation().Dot( Quat::V_Identity ) ), 0.95f );
}

TEST_F( PhysicsComponentTests, ItsLockedRotationIsSavedAndKeepsItsEntityUpright )
{
	shared<PhysicsComponent> body = Add( m_Entity );
	body->Editor_SetCapsule( 0.3f, 1.8f );
	body->SetLocalPose( RigidTransform( Vec3( 0.0f, 0.9f, 0.0f ), GetQuatFromEuler( Vec3( 30.0f, 0.0f, 0.0f ) ) ) );
	body->SetLockedRotation( true, false, true );
	body->SetInitialAngularVelocity( Vec3( 1.0f, 0.0f, 1.0f ) );

	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	PhysicsActor& restored = *m_Level.GetPhysicsWorld().GetActors()[0];
	EXPECT_TRUE( restored.GetBody().HasLockedRotation() );
	restored.ApplyImpulseAt( Vec3( 2.0f, 0.0f, 0.0f ), restored.GetCentroid() + Vec3( 0.0f, 0.5f, 0.0f ) );
	for( int i = 0; i < 60; ++i )
	{
		Step();
	}
	const Entity& entity = *m_Level.GetEntities()[0];
	EXPECT_GT( entity.GetPosition().x, 1.0f );
	EXPECT_NEAR( fabsf( entity.GetRotation().Dot( Quat::V_Identity ) ), 1.0f, 1e-6f );

	// Note: Y isn't locked
	restored.ApplyImpulseAt( Vec3( 1.0f, 0.0f, 0.0f ), restored.GetCentroid() + Vec3( 0.0f, 0.0f, 0.5f ) );
	EXPECT_GT( fabsf( restored.GetAngularVelocity().y ), 0.1f );
}

TEST_F( PhysicsComponentTests, ASnapshotKeepsWhereTheColliderIs )
{
	shared<PhysicsComponent> collider = Add( m_Entity );
	collider->SetLocalPose( RigidTransform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 30.0f, 20.0f, 10.0f ) ) ) );
	const RigidTransform pose = collider->GetLocalPose();

	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	EXPECT_EQ( m_Level.GetEntities()[0]->GetComponent<PhysicsComponent>()->GetLocalPose(), pose );
	const RigidTransform restored = m_Level.GetPhysicsWorld().GetActors()[0]->GetBodyPose( 0 );
	EXPECT_TRUE( IsClose( restored.position, pose.position, 1e-6f ) );
	EXPECT_NEAR( fabsf( restored.rotation.Dot( pose.rotation ) ), 1.0f, 1e-6f );
	EXPECT_TRUE( IsClose( m_Level.GetEntities()[0]->GetPosition(), Vec3::V_Zero, 1e-6f ) );
}

// Note: The local pose moves one box and the entity's transform moves the other
TEST_F( PhysicsComponentTests, OnlyWhereTheShapeIsCounts )
{
	const Quat turn  = GetQuatFromEuler( Vec3( 25.0f, 10.0f, 40.0f ) );
	Entity*    floor = m_Level.CreateEntity( "Floor" );
	floor->AddComponent<PhysicsComponent>()->Editor_SetBox( Vec3( 40.0f, 1.0f, 40.0f ) );
	floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );

	Entity* plain = m_Level.CreateEntity( "Plain" );
	m_Entity->SetPosition( Vec3( 0.0f, 1.0f, 0.0f ) );
	plain->SetPosition( Vec3( 1.0f, 3.0f, 10.0f ) );
	plain->SetRotation( turn );
	shared<PhysicsComponent> moved   = Add( m_Entity );
	shared<PhysicsComponent> unmoved = Add( plain );
	moved->SetLocalPose( RigidTransform( Vec3( 1.0f, 2.0f, 0.0f ), GetQuatFromEuler( Vec3( 25.0f, 10.0f, 40.0f ) ) ) );
	moved->Editor_SetBox( Vec3( 1.0f, 0.5f, 2.0f ) );
	unmoved->Editor_SetBox( Vec3( 1.0f, 0.5f, 2.0f ) );
	for( int i = 0; i < 180; ++i )
	{
		Step();
		ASSERT_TRUE( IsClose( moved->GetOwner()->GetActor()->GetCentroid() + Vec3( 0.0f, 0.0f, 10.0f ), unmoved->GetOwner()->GetActor()->GetCentroid(), 1e-2f ) ) << i;
		ASSERT_NEAR( fabsf( moved->GetOwner()->GetActor()->GetBodyPose( 0 ).rotation.Dot( unmoved->GetOwner()->GetActor()->GetBodyPose( 0 ).rotation ) ), 1.0f, 1e-3f ) << i;
	}
	EXPECT_LT( moved->GetOwner()->GetActor()->GetCentroid().y, 1.0f );
}

TEST_F( PhysicsComponentTests, ItIsInTheSamePlaceWhateverItsType )
{
	m_Entity->SetPosition( Vec3( 1.0f, 2.0f, 3.0f ) );
	m_Entity->SetRotation( GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	shared<PhysicsComponent> physics = m_Entity->AddComponent<PhysicsComponent>();
	physics->SetLocalPose( RigidTransform( Vec3( 1.0f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 30.0f ) ) ) );
	const RigidTransform before = physics->GetOwner()->GetActor()->GetBodyPose( 0 );
	EXPECT_TRUE( IsClose( before.position, TransformPoint( RigidTransform( m_Entity->GetTransform() ), Vec3( 1.0f, 0.0f, 0.0f ) ), 1e-5f ) );

	physics->SetBodyType( BodyType::Dynamic );
	EXPECT_TRUE( physics->GetOwner()->GetActor()->GetBodyPose( 0 ) == before );

	// Note: The scale of the entity also moves the center
	m_Entity->SetScale( Vec3( 3.0f, 1.0f, 1.0f ) );
	const Vec3 stretched = TransformPoint( RigidTransform( m_Entity->GetTransform() ), Vec3( 3.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( physics->GetOwner()->GetActor()->GetBodyPose( 0 ).position, stretched, 1e-5f ) );
	physics->SetBodyType( BodyType::Static );
	EXPECT_TRUE( IsClose( physics->GetOwner()->GetActor()->GetBodyPose( 0 ).position, stretched, 1e-5f ) );
}

// Note: The entity is drawn one step behind its body, and turning it shouldn't take the body back there
TEST_F( PhysicsComponentTests, TurningTheEntityEachFrameDoesntSlowItsBody )
{
	shared<PhysicsComponent> body = Add( m_Entity, BodyType::Kinematic );
	body->GetOwner()->GetActor()->SetLinearVelocity( Vec3::V_Right );
	for( int i = 0; i < 60; ++i )
	{
		m_Entity->SetRotation( GetQuatFromEuler( Vec3( 0.0f, static_cast<float>( i ), 0.0f ) ) );
		Step();
	}
	EXPECT_NEAR( body->GetOwner()->GetActor()->GetCentroid().x, 1.0f, 1e-3f );
	EXPECT_NEAR( body->GetOwner()->GetActor()->GetBodyPose( 0 ).rotation.Dot( GetQuatFromEuler( Vec3( 0.0f, 59.0f, 0.0f ) ) ), 1.0f, 1e-5f );
}

TEST_F( PhysicsComponentTests, ItsInertiaFollowsItsShape )
{
	shared<PhysicsComponent> physics = Add( m_Entity );
	physics->SetMass( 6.0f );
	EXPECT_TRUE( IsClose( physics->GetOwner()->GetActor()->GetBody().GetInertia(), Vec3( 1.0f, 1.0f, 1.0f ), 1e-5f ) );
	physics->Editor_SetBox( Vec3( 1.0f, 2.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( physics->GetOwner()->GetActor()->GetBody().GetInertia(), Vec3( 2.5f, 1.0f, 2.5f ), 1e-5f ) );
}

TEST_F( PhysicsComponentTests, TheEntitysScaleStretchesTheCollider )
{
	shared<PhysicsComponent> body = Add( m_Entity );
	body->SetMass( 6.0f );
	m_Entity->SetScale( Vec3( 1.0f, -2.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( body->GetOwner()->GetActor()->GetBody().GetInertia(), Vec3( 2.5f, 1.0f, 2.5f ), 1e-5f ) );

	m_Entity->SetScale( Vec3( 2.0f, 3.0f, 1.0f ) );
	body->Editor_SetCapsule( 0.5f, 2.0f );
	EXPECT_FLOAT_EQ( body->GetOwner()->GetActor()->GetCollider().GetRadius(), 1.0f );
	EXPECT_FLOAT_EQ( static_cast<const CapsuleCollider&>( body->GetOwner()->GetActor()->GetCollider() ).GetHalfHeight(), 2.0f );
	body->Editor_SetCylinder( 0.5f, 2.0f );
	EXPECT_EQ( body->GetOwner()->GetActor()->GetCollider().GetType(), ColliderType::Cylinder );
	EXPECT_FLOAT_EQ( static_cast<const CylinderCollider&>( body->GetOwner()->GetActor()->GetCollider() ).GetCylinder().radius, 1.0f );
	EXPECT_FLOAT_EQ( static_cast<const CylinderCollider&>( body->GetOwner()->GetActor()->GetCollider() ).GetHalfHeight(), 3.0f );
	body->Editor_SetSphere( 0.5f );
	EXPECT_FLOAT_EQ( body->GetOwner()->GetActor()->GetCollider().GetRadius(), 1.5f );
}

TEST_F( PhysicsComponentTests, NoMassOrSizeStillGivesABodyThatMoves )
{
	shared<PhysicsComponent> body = Add( m_Entity );
	body->Editor_SetBox( Vec3::V_Zero );
	body->SetMass( 0.0f );

	EXPECT_GT( body->GetOwner()->GetActor()->GetBody().GetMass(), 0.0f );
	EXPECT_GT( body->GetOwner()->GetActor()->GetBody().GetInertia().x, 0.0f );
}

TEST_F( PhysicsComponentTests, LeavesTheWorldWithItsComponentOrEntity )
{
	const PhysicsWorld& world = m_Level.GetPhysicsWorld();
	Add( m_Entity );
	Entity* other = m_Level.CreateEntity( "Other" );
	Add( other, BodyType::Static );
	Step();
	EXPECT_EQ( world.GetBodies().size(), 2u );
	EXPECT_EQ( world.GetPairs().size(), 1u );

	ASSERT_TRUE( m_Entity->RemoveComponent<PhysicsComponent>() );
	EXPECT_EQ( world.GetActors().size(), 1u );
	EXPECT_EQ( world.GetBodies().size(), 1u );
	EXPECT_TRUE( world.GetPairs().empty() );
	ASSERT_TRUE( m_Level.RemoveEntity( other->GetId() ) );
	EXPECT_TRUE( world.GetActors().empty() );

	Add( m_Entity );
	Step();
	m_Level.ClearEntities();
	EXPECT_TRUE( world.GetActors().empty() );
}

TEST_F( PhysicsComponentTests, ItIsAWallUntilItIsToldToMove )
{
	shared<PhysicsComponent> physics = m_Entity->AddComponent<PhysicsComponent>();
	EXPECT_EQ( physics->GetBodyType(), BodyType::Static );
	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	EXPECT_TRUE( m_Entity->GetPosition() == Vec3::V_Zero );

	physics->SetBodyType( BodyType::Dynamic );
	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	EXPECT_LT( m_Entity->GetPosition().y, -1.0f );
}

TEST_F( PhysicsComponentTests, AnEntityHasOnlyOneWhateverItsType )
{
	LogCapture log;
	EXPECT_TRUE( m_Entity->Editor_CanAddComponent( "PhysicsComponent" ) );
	EXPECT_TRUE( m_Entity->Editor_CanAddComponent( "WheeledComponent" ) );
	EXPECT_FALSE( m_Entity->Editor_CanAddComponent( "MissingComponent" ) );

	ASSERT_NE( m_Entity->AddComponent<WheeledComponent>(), nullptr );
	EXPECT_FALSE( m_Entity->Editor_CanAddComponent( "PhysicsComponent" ) );
	EXPECT_FALSE( m_Entity->Editor_CanAddComponent( "WheeledComponent" ) );
	EXPECT_EQ( m_Entity->AddComponent<PhysicsComponent>(), nullptr );
	EXPECT_EQ( m_Entity->Editor_AddComponentByName( "PhysicsComponent" ), nullptr );
	EXPECT_TRUE( log.Contains( "already has a PhysicsComponent" ) );
	EXPECT_EQ( m_Level.GetPhysicsWorld().GetBodies().size(), 1u );

	// Note: Adds them in the other order, and then again after removing the component
	ASSERT_TRUE( m_Entity->RemoveComponent<PhysicsComponent>() );
	ASSERT_NE( m_Entity->AddComponent<PhysicsComponent>(), nullptr );
	EXPECT_EQ( m_Entity->AddComponent<WheeledComponent>(), nullptr );
	EXPECT_EQ( m_Entity->GetComponents().size(), 1u );
}

TEST_F( PhysicsComponentTests, OneThatDerivesFromItIsSavedWhole )
{
	shared<WheeledComponent> wheeled = m_Entity->AddComponent<WheeledComponent>();
	wheeled->SetBodyType( BodyType::Dynamic );
	wheeled->Editor_SetCapsule( 0.25f, 3.0f );
	wheeled->m_WheelCount = 6;

	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	const Entity& entity = *m_Level.GetEntities()[0];
	ASSERT_NE( entity.GetComponent<WheeledComponent>(), nullptr );
	EXPECT_EQ( entity.GetComponent<WheeledComponent>()->m_WheelCount, 6 );
	const PhysicsComponent& physics = *entity.GetComponent<PhysicsComponent>();
	EXPECT_EQ( physics.GetBodyType(), BodyType::Dynamic );
	EXPECT_EQ( physics.GetOwner()->GetActor()->GetCollider().GetType(), ColliderType::Capsule );
	EXPECT_EQ( physics.GetOwner()->GetActor()->GetCollider().GetRadius(), 0.25f );
}

// Note: A level that was edited by hand could have two
TEST_F( PhysicsComponentTests, ASecondOneInALevelIsIgnored )
{
	m_Entity->AddComponent<PhysicsComponent>();
	Json::Value components;
	ASSERT_TRUE( m_Entity->SerializeComponents( components ) );
	Entity* other = m_Level.CreateEntity( "Other" );
	other->AddComponent<WheeledComponent>();
	Json::Value wheeled;
	ASSERT_TRUE( other->SerializeComponents( wheeled ) );
	components.append( wheeled[0] );

	LogCapture log;
	EXPECT_TRUE( m_Entity->DeserializeComponents( components ) );
	EXPECT_TRUE( log.Contains( "ignoring a duplicate WheeledComponent" ) );
	EXPECT_EQ( m_Entity->GetComponents().size(), 1u );
}

// Note: Like Play and Stop do
TEST_F( PhysicsComponentTests, ASnapshotBringsTheBodyBackAsItWas )
{
	m_Entity->SetPosition( Vec3( 0.0f, 5.0f, 0.0f ) );
	shared<PhysicsComponent> body = Add( m_Entity );
	body->Editor_SetCapsule( 0.25f, 3.0f );
	body->SetMass( 4.0f );
	body->SetInitialLinearVelocity( Vec3( 1.0f, 2.0f, 3.0f ) );
	body->SetInitialAngularVelocity( Vec3( 0.5f, 0.0f, 0.0f ) );
	const Vec3 inertia = body->GetOwner()->GetActor()->GetBody().GetInertia();

	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );

	ASSERT_EQ( m_Level.GetPhysicsWorld().GetBodies().size(), 1u );
	const PhysicsActor* restored = m_Level.GetPhysicsWorld().GetActors()[0].get();
	EXPECT_EQ( restored->GetBodyType(), BodyType::Dynamic );
	EXPECT_FLOAT_EQ( restored->GetMass(), 4.0f );
	EXPECT_TRUE( IsClose( restored->GetBody().GetInertia(), inertia, 1e-5f ) );
	EXPECT_TRUE( IsClose( restored->GetCentroid(), Vec3( 0.0f, 5.0f, 0.0f ), 1e-5f ) );

	// Note: The body starts again with its initial velocities
	const PhysicsWorld& world = m_Level.GetPhysicsWorld();
	EXPECT_TRUE( restored->GetLinearVelocity() == Vec3::V_Zero );
	Step();
	EXPECT_TRUE( IsClose( restored->GetLinearVelocity(), Vec3( 1.0f, 2.0f, 3.0f ) + world.GetGravity() * Scalar( world.GetStepTime() ), 1e-5f ) );
	EXPECT_TRUE( IsClose( restored->GetAngularVelocity(), Vec3( 0.5f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST_F( PhysicsComponentTests, ItsInitialVelocityIsOnlyForTheFirstStep )
{
	m_Level.GetPhysicsWorld().SetGravity( Vec3::V_Zero );
	shared<PhysicsComponent> body = Add( m_Entity );
	body->SetInitialLinearVelocity( Vec3::V_Right );
	body->SetInitialAngularVelocity( Vec3::V_Up );
	m_Level.Editor_Update( 1.0f );
	EXPECT_TRUE( body->GetOwner()->GetActor()->GetLinearVelocity() == Vec3::V_Zero );

	// Note: An impulse before the first step also counts, like for a bullet that was just fired
	body->GetOwner()->GetActor()->ApplyImpulse( Vec3::V_Back );
	Step();
	EXPECT_TRUE( IsClose( body->GetOwner()->GetActor()->GetLinearVelocity(), Vec3::V_Right + Vec3::V_Back, 1e-6f ) );
	EXPECT_TRUE( IsClose( body->GetOwner()->GetActor()->GetAngularVelocity(), Vec3::V_Up, 1e-6f ) );
	EXPECT_GT( body->GetOwner()->GetActor()->GetCentroid().x, 0.0f );

	body->GetOwner()->GetActor()->SetLinearVelocity( Vec3::V_Zero );
	body->GetOwner()->GetActor()->SetAngularVelocity( Vec3::V_Zero );
	Step();
	EXPECT_TRUE( body->GetOwner()->GetActor()->GetLinearVelocity() == Vec3::V_Zero );
	EXPECT_TRUE( body->GetOwner()->GetActor()->GetAngularVelocity() == Vec3::V_Zero );
}

TEST_F( PhysicsComponentTests, AStaticOneKeepsItsInitialVelocityUntilItCanMove )
{
	shared<PhysicsComponent> body = Add( m_Entity );
	body->SetInitialLinearVelocity( Vec3::V_Right );
	body->SetBodyType( BodyType::Static );
	Step();
	EXPECT_TRUE( body->GetOwner()->GetActor()->GetLinearVelocity() == Vec3::V_Zero );

	body->SetBodyType( BodyType::Kinematic );
	Step();
	EXPECT_TRUE( body->GetOwner()->GetActor()->GetLinearVelocity() == Vec3::V_Right );
}

TEST_F( PhysicsComponentTests, ItsPairsFollowItsEntityAndItsType )
{
	m_Level.GetPhysicsWorld().SetGravity( Vec3::V_Zero );
	shared<PhysicsComponent> physics     = Add( m_Entity );
	Entity*                  wall        = m_Level.CreateEntity( "Wall" );
	shared<PhysicsComponent> wallPhysics = Add( wall, BodyType::Static );
	auto                     countPairs  = [this]() {
		Step();
		return m_Level.GetPhysicsWorld().GetPairs().size();
	};
	EXPECT_EQ( countPairs(), 1u );

	wall->SetPosition( Vec3( 5.0f, 0.0f, 0.0f ) );
	EXPECT_EQ( countPairs(), 0u );
	m_Entity->SetPosition( Vec3( 4.5f, 0.0f, 0.0f ) );
	EXPECT_EQ( countPairs(), 1u );

	// Note: The local pose and the scale of the entity also move a static body
	wallPhysics->SetLocalPose( RigidTransform( Vec3( 2.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	EXPECT_EQ( countPairs(), 0u );
	wall->SetScale( Vec3( -1.0f, 1.0f, 1.0f ) );
	m_Entity->SetPosition( Vec3( 3.0f, 0.0f, 0.0f ) );
	EXPECT_EQ( countPairs(), 1u );

	// Note: When both are static, they don't push each other
	physics->SetBodyType( BodyType::Static );
	EXPECT_EQ( countPairs(), 0u );
	wallPhysics->SetBodyType( BodyType::Dynamic );
	EXPECT_EQ( countPairs(), 1u );
	ASSERT_TRUE( m_Entity->RemoveComponent<PhysicsComponent>() );
	EXPECT_TRUE( m_Level.GetPhysicsWorld().GetPairs().empty() );
}

TEST_F( PhysicsComponentTests, ASnapshotKeepsTheFlagsAndPairs )
{
	CollisionFlags bodyFlags;
	bodyFlags.types = 1u << 4;
	CollisionFlags floorFlags;
	floorFlags.resolve = 1u << 4;
	Add( m_Entity )->SetCollisionFlags( bodyFlags );
	m_Level.CreateEntity( "Floor" )->AddComponent<PhysicsComponent>()->SetCollisionFlags( floorFlags );

	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	Step();
	EXPECT_EQ( m_Level.GetPhysicsWorld().GetPairs().size(), 1u );

	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	EXPECT_TRUE( m_Level.GetPhysicsWorld().GetPairs().empty() );
	Step();
	ASSERT_EQ( m_Level.GetPhysicsWorld().GetPairs().size(), 1u );
	const ActorPair& pair = m_Level.GetPhysicsWorld().GetPairs()[0];
	EXPECT_EQ( Max( pair.first->GetCollider().GetCollisionFlags().types, pair.second->GetCollider().GetCollisionFlags().types ), 1u << 4 );
}

// Note: Only the second box has restitution, so only that one bounces
TEST_F( PhysicsComponentTests, EntitiesLandOnOthersAlsoAfterASnapshot )
{
	Entity* floor = m_Level.CreateEntity( "Floor" );
	floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );
	floor->AddComponent<PhysicsComponent>()->Editor_SetBox( Vec3( 20.0f, 1.0f, 20.0f ) );

	Entity* bouncy = m_Level.CreateEntity( "Bouncy" );
	bouncy->SetPosition( Vec3( 5.0f, 2.0f, 0.0f ) );
	m_Entity->SetPosition( Vec3( 0.0f, 2.0f, 0.0f ) );
	for( Entity* entity : { m_Entity, bouncy } )
	{
		Add( entity )->Editor_SetBox( Vec3::V_One );
	}
	bouncy->GetComponent<PhysicsComponent>()->SetFriction( 0.25f );
	bouncy->GetComponent<PhysicsComponent>()->SetRestitution( 1.0f );

	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	for( int run = 0; run < 2; ++run )
	{
		ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
		const Entity* dropped = nullptr;
		const Entity* bounced = nullptr;
		for( const unique<Entity>& entity : m_Level.GetEntities() )
		{
			dropped = entity->GetName() == "Body" ? entity.get() : dropped;
			bounced = entity->GetName() == "Bouncy" ? entity.get() : bounced;
		}
		EXPECT_EQ( bounced->GetActor()->GetCollider().GetFriction(), 0.25f );

		// Note: It takes 33 steps to fall, and the same to go up again
		for( int i = 0; i < 66; ++i )
		{
			Step();
		}
		EXPECT_NEAR( dropped->GetPosition().y, 0.5f, 0.02f );
		EXPECT_GT( bounced->GetPosition().y, 1.7f );
	}
}

TEST_F( PhysicsComponentTests, BothEntitiesAreToldOnceThePhysicsHasStepped )
{
	Entity* zone = m_Level.CreateEntity( "Zone" );
	zone->AddComponent<PhysicsComponent>()->SetCollisionFlags( MakeDetectFlags() );
	shared<ZoneComponent> events = zone->AddComponent<ZoneComponent>();

	Add( m_Entity );
	shared<ZoneComponent> bodyEvents = m_Entity->AddComponent<ZoneComponent>();
	const u64             id         = m_Entity->GetId();
	Step();
	EXPECT_EQ( bodyEvents->started, std::vector<u64>{ zone->GetId() } );
	EXPECT_EQ( events->started, std::vector<u64>{ id } );
	EXPECT_TRUE( events->ended.empty() );

	m_Entity->SetPosition( Vec3( 0.0f, 50.0f, 0.0f ) );
	Step();
	Step();
	EXPECT_EQ( events->ended, std::vector<u64>{ id } );

	// Note: The entity is removed while it is inside. The zone is told in the next frame, and the id doesn't find any entity
	m_Entity->SetPosition( Vec3::V_Zero );
	Step();
	ASSERT_TRUE( m_Level.RemoveEntity( id ) );
	EXPECT_EQ( events->ended.size(), 1u );
	Step();
	EXPECT_EQ( events->started, ( std::vector<u64>{ id, id } ) );
	EXPECT_EQ( events->ended, ( std::vector<u64>{ id, id } ) );
	EXPECT_EQ( m_Level.FindEntity( id ), nullptr );
}

TEST_F( PhysicsComponentTests, AnEventForAnEntityRemovedByAnotherIsDropped )
{
	std::vector<shared<ZoneComponent>> zones;
	std::vector<u64>                   ids;
	for( int i = 0; i < 2; ++i )
	{
		Entity* zone = m_Level.CreateEntity( "Zone" );
		zone->AddComponent<PhysicsComponent>()->SetCollisionFlags( MakeDetectFlags() );
		zones.push_back( zone->AddComponent<ZoneComponent>() );
		ids.push_back( zone->GetId() );
	}
	zones[0]->onStartedFn = [this, &ids]() { m_Level.RemoveEntity( ids[1] ); };

	Add( m_Entity );
	Step();
	EXPECT_EQ( zones[0]->started.size(), 1u );
	EXPECT_TRUE( zones[1]->started.empty() );
}

TEST_F( PhysicsComponentTests, QueriesFindAnEntityWhereItWasJustMoved )
{
	Add( m_Entity, BodyType::Kinematic );
	Entity* wall = m_Level.CreateEntity( "Wall" );
	wall->AddComponent<PhysicsComponent>();
	m_Entity->SetPosition( Vec3( 30.0f, 0.0f, 0.0f ) );
	wall->SetPosition( Vec3( 60.0f, 0.0f, 0.0f ) );

	const PhysicsWorld& world = m_Level.GetPhysicsWorld();
	const Ray           ray( Vec3( 10.0f, 0.0f, 0.0f ), Vec3::V_Right );
	QueryHit            hit;
	ASSERT_TRUE( world.Raycast( ray, 100.0f, hit ) );
	EXPECT_NEAR( hit.distance, 19.5f, 1e-4f );
	EXPECT_EQ( Entity::FromActor( hit.actor ), m_Entity );

	ASSERT_TRUE( m_Entity->RemoveComponent<PhysicsComponent>() );
	m_Entity->SetPosition( Vec3::V_Zero );
	ASSERT_TRUE( world.Raycast( ray, 100.0f, hit ) );
	EXPECT_EQ( Entity::FromActor( hit.actor ), wall );
	EXPECT_EQ( Entity::FromActor( nullptr ), nullptr );
}

TEST_F( PhysicsComponentTests, ItsColliderHasTheSettingsOfTheComponent )
{
	shared<PhysicsComponent> component = m_Entity->AddComponent<PhysicsComponent>();
	const Collider&          collider  = component->GetOwner()->GetActor()->GetCollider();
	EXPECT_EQ( collider.GetCollisionFlags().resolve, CollisionFlags::kAll );

	component->SetFriction( 0.1f );
	component->SetRestitution( 0.7f );
	component->SetRollingFriction( 0.05f );
	component->SetCollisionFlags( MakeDetectFlags() );
	EXPECT_EQ( collider.GetFriction(), 0.1f );
	EXPECT_EQ( collider.GetRestitution(), 0.7f );
	EXPECT_EQ( collider.GetRollingFriction(), 0.05f );
	EXPECT_EQ( collider.GetCollisionFlags().resolve, 0u );
	EXPECT_EQ( collider.GetCollisionFlags().detect, CollisionFlags::kAll );
}

TEST_F( PhysicsComponentTests, AnotherTypeKeepsTheBodyAndTheSettings )
{
	shared<PhysicsComponent> component = Add( m_Entity );
	const PhysicsActor*      actor     = m_Entity->GetActor();
	const RigidBody*         body      = &actor->GetBody();
	component->SetFriction( 0.1f );
	component->Editor_SetSphere( 0.25f );

	const Collider& collider = component->GetOwner()->GetActor()->GetCollider();
	EXPECT_EQ( collider.GetType(), ColliderType::Sphere );
	EXPECT_EQ( collider.GetFriction(), 0.1f );
	EXPECT_EQ( Entity::FromActor( actor ), m_Entity );
	EXPECT_EQ( &m_Entity->GetActor()->GetBody(), body );
	EXPECT_EQ( m_Level.GetPhysicsWorld().GetActors().size(), 1u );

	component->Editor_SetSphere( 0.5f );
	EXPECT_EQ( &m_Entity->GetActor()->GetBody(), body );
	EXPECT_EQ( actor->GetCollider().GetRadius(), 0.5f );
	EXPECT_EQ( actor->GetCollider().GetFriction(), 0.1f );
}

TEST_F( PhysicsComponentTests, ASnapshotKeepsEachResponse )
{
	CollisionFlags flags;
	flags.SetResponse( 1u << 31, CollisionResponse::Detect );
	flags.SetResponse( 1u << 5, CollisionResponse::Ignore );
	m_Entity->AddComponent<PhysicsComponent>()->SetCollisionFlags( flags );
	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );

	const CollisionFlags& restored = m_Level.GetEntities()[0]->GetActor()->GetCollider().GetCollisionFlags();
	EXPECT_EQ( restored.resolve, ~( 1u << 31 | 1u << 5 ) );
	EXPECT_EQ( restored.detect, 1u << 31 );
}

TEST_F( PhysicsComponentTests, TheEntityPointsAtItsActorWhileItHasTheComponent )
{
	EXPECT_EQ( m_Entity->GetActor(), nullptr );
	Add( m_Entity );
	ASSERT_NE( m_Entity->GetActor(), nullptr );
	EXPECT_EQ( m_Entity->GetActor(), m_Level.GetPhysicsWorld().GetActors()[0].get() );
	EXPECT_EQ( m_Entity->GetActor()->GetEntity(), m_Entity );
	ASSERT_TRUE( m_Entity->RemoveComponent<PhysicsComponent>() );
	EXPECT_EQ( m_Entity->GetActor(), nullptr );
	m_Entity->SetPosition( Vec3::V_Right );
}

TEST_F( PhysicsComponentTests, MovingTheEntityPlacesItsActorRightAway )
{
	shared<PhysicsComponent> physics = Add( m_Entity );
	physics->SetLocalPose( RigidTransform( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 30.0f ) ) ) );
	const ScaledTransform transform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 50.0f, 0.0f ) ), Vec3( 2.0f, 2.0f, 2.0f ) );
	m_Entity->SetTransform( transform );

	// Note: The scale also moves the bodies away from the entity
	const PhysicsActor& actor = *m_Entity->GetActor();
	EXPECT_TRUE( IsClose( actor.GetInterpolatedPose().position, transform.position, 1e-5f ) );
	EXPECT_NEAR( fabsf( actor.GetInterpolatedPose().rotation.Dot( transform.rotation ) ), 1.0f, 1e-6f );
	EXPECT_TRUE( IsClose( actor.GetCentroid(), Vec3( 1.0f, 4.0f, 3.0f ), 1e-5f ) );
	EXPECT_TRUE( m_Entity->GetPosition() == transform.position );
	EXPECT_TRUE( m_Entity->GetScale() == transform.scale );
}

TEST_F( PhysicsComponentTests, TouchingAnActorOfNobodySendsNothing )
{
	Add( m_Entity );
	shared<ZoneComponent> events = m_Entity->AddComponent<ZoneComponent>();

	PhysicsActor& zone = *m_Level.GetPhysicsWorld().CreateActor();
	zone.SetCollider( new_unique<SphereCollider>( 1.0f ) );
	zone.SetCollisionFlags( MakeDetectFlags() );
	zone.SetBodyType( BodyType::Static );
	zone.SetInterpolatedPose( RigidTransform( m_Entity->GetTransform() ) );
	Step();

	EXPECT_EQ( m_Level.GetPhysicsWorld().GetDetectedPairs().size(), 1u );
	EXPECT_TRUE( events->started.empty() );
	EXPECT_EQ( Entity::FromActor( &zone ), nullptr );
	m_Level.GetPhysicsWorld().DestroyActor( &zone );
}
