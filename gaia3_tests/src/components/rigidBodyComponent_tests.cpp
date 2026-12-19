#include <components/colliderComponent.h>
#include <components/rigidBodyComponent.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/sphereCollider.h>
#include <scene/level.h>

#include <gtest/gtest.h>

#include <functional>
#include <math.h>
#include <vector>

namespace
{
// Writes down what its entity's collider is told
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

// Note: Pushes nothing
CollisionFlags MakeDetectFlags()
{
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	return flags;
}

class RigidBodyComponentTests : public testing::Test
{
protected:
	void SetUp() override { m_Entity = m_Level.CreateEntity( "Body" ); }

	void Step() { m_Level.Update( UpdateGroup::Game, m_Level.GetPhysicsWorld().GetStepTime() ); }

	Level   m_Level;
	Entity* m_Entity = nullptr;
};
} // namespace

TEST_F( RigidBodyComponentTests, FallsWithItsEntityWhileTheGameAdvances )
{
	m_Entity->SetScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	m_Level.Update( UpdateGroup::Always, 1.0f );
	EXPECT_TRUE( m_Entity->GetPosition() == Vec3::V_Zero );

	Step();
	Step();
	EXPECT_LT( m_Entity->GetPosition().y, 0.0f );
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), body->GetBody().GetInterpolatedPose().position, 1e-6f ) );
	EXPECT_TRUE( m_Entity->GetScale() == Vec3( 2.0f, 2.0f, 2.0f ) );
}

TEST_F( RigidBodyComponentTests, TheBodyFollowsItsEntityMovedByTheGame )
{
	m_Entity->AddComponent<ColliderComponent>()->SetLocalPose( RigidTransform( Vec3( 1.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	body->GetBody().SetLinearVelocity( Vec3( 0.0f, 0.0f, 4.0f ) );

	const Quat turned = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) );
	m_Entity->SetPosition( Vec3( 0.0f, 10.0f, 0.0f ) );
	m_Entity->SetRotation( turned );

	EXPECT_TRUE( IsClose( body->GetBody().GetCentroid(), Vec3( 0.0f, 11.0f, 0.0f ), 1e-5f ) );
	EXPECT_NEAR( body->GetBody().GetOrientation().Dot( turned ), 1.0f, 1e-5f );
	EXPECT_TRUE( body->GetBody().GetLinearVelocity() == Vec3( 0.0f, 0.0f, 4.0f ) );
}

// Note: It turns around the collider's center, so the entity goes around it
TEST_F( RigidBodyComponentTests, TurnsAroundItsCollidersCenter )
{
	m_Entity->AddComponent<ColliderComponent>()->SetLocalPose( RigidTransform( Vec3( 1.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	body->SetType( BodyType::Kinematic );
	body->GetBody().SetAngularVelocity( Vec3( 0.0f, 0.0f, ToRadians( 180.0f ) ) );

	// Note: The entity is drawn one step behind
	for( int i = 0; i < 61; ++i )
	{
		Step();
	}
	EXPECT_TRUE( IsClose( body->GetBody().GetCentroid(), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), Vec3( 2.0f, 0.0f, 0.0f ), 1e-3f ) );
}

TEST_F( RigidBodyComponentTests, MovingItsColliderDoesntMoveOrPushIt )
{
	m_Level.GetPhysicsWorld().SetGravity( Vec3::V_Zero );
	shared<ColliderComponent>  collider = m_Entity->AddComponent<ColliderComponent>();
	shared<RigidBodyComponent> body     = m_Entity->AddComponent<RigidBodyComponent>();
	m_Entity->SetPosition( Vec3( 1.0f, 2.0f, 3.0f ) );
	body->SetInitialLinearVelocity( Vec3::V_Right );
	body->SetInitialAngularVelocity( Vec3( 0.0f, 0.0f, 2.0f ) );
	for( int i = 0; i < 10; ++i )
	{
		Step();
	}

	const Vec3 point( 4.0f, 5.0f, 6.0f );
	const Vec3 velocity = body->GetBody().GetVelocityAt( point );
	const Vec3 position = m_Entity->GetPosition();
	collider->SetLocalPose( RigidTransform( Vec3( 0.0f, 2.0f, 0.0f ), Quat::V_Identity ) );
	EXPECT_TRUE( m_Entity->GetPosition() == position );
	EXPECT_TRUE( IsClose( body->GetBody().GetVelocityAt( point ), velocity, 1e-5f ) );
	EXPECT_TRUE( body->GetBody().GetCentroid() == body->GetBody().GetPose().position );

	// Note: From a body ahead of its entity, so a step later it is where it would have been anyway
	const RigidTransform entityPose = body->GetBody().GetPose() * Inverse( collider->GetLocalPose() );
	collider->SetLocalPose( RigidTransform( Vec3( 0.0f, 2.0f, 0.0f ), GetQuatFromEuler( Vec3( 20.0f, 40.0f, 60.0f ) ) ) );
	EXPECT_TRUE( m_Entity->GetPosition() == position );
	EXPECT_TRUE( IsClose( body->GetBody().GetVelocityAt( point ), velocity, 1e-5f ) );
	const RigidTransform turned = body->GetBody().GetPose() * Inverse( collider->GetLocalPose() );
	EXPECT_TRUE( IsClose( turned.position, entityPose.position, 1e-5f ) );
	EXPECT_NEAR( fabsf( turned.rotation.Dot( entityPose.rotation ) ), 1.0f, 1e-5f );
}

// Note: Where the collider is from its entity stays the same while it is simulated
TEST_F( RigidBodyComponentTests, ALeaningColliderLeavesItsEntityUpright )
{
	m_Entity->SetPosition( Vec3( 3.0f, 5.0f, 1.0f ) );
	shared<ColliderComponent> collider = m_Entity->AddComponent<ColliderComponent>();
	collider->SetCapsule( 0.3f, 1.8f );
	collider->SetLocalPose( RigidTransform( Vec3( 0.0f, 0.9f, 0.0f ), GetQuatFromEuler( Vec3( 30.0f, 0.0f, 0.0f ) ) ) );
	shared<RigidBodyComponent> body  = m_Entity->AddComponent<RigidBodyComponent>();
	const Quat                 leans = GetQuatFromEuler( Vec3( 30.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( body->GetBody().GetCentroid(), Vec3( 3.0f, 5.9f, 1.0f ), 1e-5f ) );
	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	EXPECT_LT( m_Entity->GetPosition().y, 4.5f );
	EXPECT_NEAR( fabsf( m_Entity->GetRotation().Dot( Quat::V_Identity ) ), 1.0f, 1e-6f );
	EXPECT_NEAR( fabsf( body->GetBody().GetOrientation().Dot( leans ) ), 1.0f, 1e-6f );

	// Note: A turn of the body is one of the entity, around the middle of the capsule
	body->GetBody().SetAngularVelocity( Vec3( 0.0f, 2.0f, 0.0f ) );
	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	const RigidTransform expected = body->GetBody().GetInterpolatedPose() * Inverse( collider->GetLocalPose() );
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), expected.position, 1e-5f ) );
	EXPECT_LT( fabsf( m_Entity->GetRotation().Dot( Quat::V_Identity ) ), 0.95f );

	// Note: Without a collider the body is at the entity again
	const Vec3 position = m_Entity->GetPosition();
	ASSERT_TRUE( m_Entity->RemoveComponent<ColliderComponent>() );
	EXPECT_TRUE( m_Entity->GetPosition() == position );
	EXPECT_TRUE( IsClose( body->GetBody().GetInterpolatedPose().position, position, 1e-5f ) );
}

TEST_F( RigidBodyComponentTests, ItsLockedRotationIsSavedAndKeepsItsEntityUpright )
{
	shared<ColliderComponent> collider = m_Entity->AddComponent<ColliderComponent>();
	collider->SetCapsule( 0.3f, 1.8f );
	collider->SetLocalPose( RigidTransform( Vec3( 0.0f, 0.9f, 0.0f ), GetQuatFromEuler( Vec3( 30.0f, 0.0f, 0.0f ) ) ) );
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	body->SetLockedRotation( true, false, true );
	body->SetInitialAngularVelocity( Vec3( 1.0f, 0.0f, 1.0f ) );

	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	RigidBody& restored = *m_Level.GetPhysicsWorld().GetBodies()[0];
	EXPECT_TRUE( restored.HasLockedRotation() );
	restored.ApplyImpulseAt( Vec3( 2.0f, 0.0f, 0.0f ), restored.GetCentroid() + Vec3( 0.0f, 0.5f, 0.0f ) );
	for( int i = 0; i < 60; ++i )
	{
		Step();
	}
	const Entity& entity = *m_Level.GetEntities()[0];
	EXPECT_GT( entity.GetPosition().x, 1.0f );
	EXPECT_NEAR( fabsf( entity.GetRotation().Dot( Quat::V_Identity ) ), 1.0f, 1e-6f );

	// Note: Y was left free
	restored.ApplyImpulseAt( Vec3( 1.0f, 0.0f, 0.0f ), restored.GetCentroid() + Vec3( 0.0f, 0.0f, 0.5f ) );
	EXPECT_GT( fabsf( restored.GetAngularVelocity().y ), 0.1f );
}

TEST_F( RigidBodyComponentTests, ASnapshotKeepsWhereTheColliderIs )
{
	shared<ColliderComponent> collider = m_Entity->AddComponent<ColliderComponent>();
	m_Entity->AddComponent<RigidBodyComponent>();
	collider->SetLocalPose( RigidTransform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 30.0f, 20.0f, 10.0f ) ) ) );
	const RigidTransform pose = collider->GetLocalPose();

	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	EXPECT_EQ( m_Level.GetEntities()[0]->GetComponent<ColliderComponent>()->GetLocalPose(), pose );
	const RigidTransform restored = m_Level.GetPhysicsWorld().GetBodies()[0]->GetPose();
	EXPECT_TRUE( IsClose( restored.position, pose.position, 1e-6f ) );
	EXPECT_NEAR( fabsf( restored.rotation.Dot( pose.rotation ) ), 1.0f, 1e-6f );
	EXPECT_TRUE( IsClose( m_Level.GetEntities()[0]->GetPosition(), Vec3::V_Zero, 1e-6f ) );
}

// Note: One box is placed by its collider and the other one by its entity
TEST_F( RigidBodyComponentTests, OnlyWhereTheShapeIsCounts )
{
	const Quat turn  = GetQuatFromEuler( Vec3( 25.0f, 10.0f, 40.0f ) );
	Entity*    floor = m_Level.CreateEntity( "Floor" );
	floor->AddComponent<ColliderComponent>()->SetBox( Vec3( 40.0f, 1.0f, 40.0f ) );
	floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );

	Entity* plain = m_Level.CreateEntity( "Plain" );
	m_Entity->SetPosition( Vec3( 0.0f, 1.0f, 0.0f ) );
	plain->SetPosition( Vec3( 1.0f, 3.0f, 10.0f ) );
	plain->SetRotation( turn );
	shared<ColliderComponent> moved = m_Entity->AddComponent<ColliderComponent>();
	moved->SetLocalPose( RigidTransform( Vec3( 1.0f, 2.0f, 0.0f ), GetQuatFromEuler( Vec3( 25.0f, 10.0f, 40.0f ) ) ) );
	moved->SetBox( Vec3( 1.0f, 0.5f, 2.0f ) );
	plain->AddComponent<ColliderComponent>()->SetBox( Vec3( 1.0f, 0.5f, 2.0f ) );
	shared<RigidBodyComponent> movedBody = m_Entity->AddComponent<RigidBodyComponent>();
	shared<RigidBodyComponent> plainBody = plain->AddComponent<RigidBodyComponent>();
	for( int i = 0; i < 180; ++i )
	{
		Step();
		ASSERT_TRUE( IsClose( movedBody->GetBody().GetCentroid() + Vec3( 0.0f, 0.0f, 10.0f ), plainBody->GetBody().GetCentroid(), 1e-2f ) ) << i;
		ASSERT_NEAR( fabsf( movedBody->GetBody().GetOrientation().Dot( plainBody->GetBody().GetOrientation() ) ), 1.0f, 1e-3f ) << i;
	}
	EXPECT_LT( movedBody->GetBody().GetCentroid().y, 1.0f );
}

TEST_F( RigidBodyComponentTests, ItsColliderIsTheSameWithOrWithoutABody )
{
	m_Entity->SetPosition( Vec3( 1.0f, 2.0f, 3.0f ) );
	m_Entity->SetRotation( GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	shared<ColliderComponent> collider = m_Entity->AddComponent<ColliderComponent>();
	collider->SetLocalPose( RigidTransform( Vec3( 1.0f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 30.0f ) ) ) );
	const RigidTransform before = collider->GetCollider().GetPose();
	EXPECT_TRUE( IsClose( before.position, TransformPoint( RigidTransform( m_Entity->GetTransform() ), Vec3( 1.0f, 0.0f, 0.0f ) ), 1e-5f ) );

	m_Entity->AddComponent<RigidBodyComponent>();
	EXPECT_TRUE( IsClose( collider->GetCollider().GetPose().position, before.position, 1e-5f ) );
	EXPECT_NEAR( fabsf( collider->GetCollider().GetPose().rotation.Dot( before.rotation ) ), 1.0f, 1e-5f );

	// Note: Its scale stretches the center too
	m_Entity->SetScale( Vec3( 3.0f, 1.0f, 1.0f ) );
	const Vec3 stretched = TransformPoint( RigidTransform( m_Entity->GetTransform() ), Vec3( 3.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( collider->GetCollider().GetPose().position, stretched, 1e-5f ) );
	ASSERT_TRUE( m_Entity->RemoveComponent<RigidBodyComponent>() );
	EXPECT_TRUE( IsClose( collider->GetCollider().GetPose().position, stretched, 1e-5f ) );
}

// Note: The entity is a step behind its body, which must not be dragged back to it
TEST_F( RigidBodyComponentTests, TurningTheEntityEachFrameDoesntSlowItsBody )
{
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	body->SetType( BodyType::Kinematic );
	body->GetBody().SetLinearVelocity( Vec3::V_Right );
	for( int i = 0; i < 60; ++i )
	{
		m_Entity->SetRotation( GetQuatFromEuler( Vec3( 0.0f, static_cast<float>( i ), 0.0f ) ) );
		Step();
	}
	EXPECT_NEAR( body->GetBody().GetCentroid().x, 1.0f, 1e-3f );
	EXPECT_NEAR( body->GetBody().GetOrientation().Dot( GetQuatFromEuler( Vec3( 0.0f, 59.0f, 0.0f ) ) ), 1.0f, 1e-5f );
}

TEST_F( RigidBodyComponentTests, ItsInertiaFollowsTheColliderWhicheverIsAddedFirst )
{
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	body->SetMass( 6.0f );
	const Vec3 withoutCollider = body->GetBody().GetInertia();

	shared<ColliderComponent> collider = m_Entity->AddComponent<ColliderComponent>();
	EXPECT_TRUE( IsClose( body->GetBody().GetInertia(), Vec3( 1.0f, 1.0f, 1.0f ), 1e-5f ) );
	collider->SetBox( Vec3( 1.0f, 2.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( body->GetBody().GetInertia(), Vec3( 2.5f, 1.0f, 2.5f ), 1e-5f ) );

	Entity* other = m_Level.CreateEntity( "Other" );
	other->AddComponent<ColliderComponent>()->SetBox( Vec3( 1.0f, 2.0f, 1.0f ) );
	shared<RigidBodyComponent> otherBody = other->AddComponent<RigidBodyComponent>();
	otherBody->SetMass( 6.0f );
	EXPECT_TRUE( otherBody->GetBody().GetInertia() == body->GetBody().GetInertia() );

	ASSERT_TRUE( m_Entity->RemoveComponent<ColliderComponent>() );
	EXPECT_TRUE( body->GetBody().GetInertia() == withoutCollider );
}

TEST_F( RigidBodyComponentTests, TheEntitysScaleStretchesTheCollider )
{
	shared<ColliderComponent>  collider = m_Entity->AddComponent<ColliderComponent>();
	shared<RigidBodyComponent> body     = m_Entity->AddComponent<RigidBodyComponent>();
	body->SetMass( 6.0f );
	m_Entity->SetScale( Vec3( 1.0f, -2.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( body->GetBody().GetInertia(), Vec3( 2.5f, 1.0f, 2.5f ), 1e-5f ) );

	m_Entity->SetScale( Vec3( 2.0f, 3.0f, 1.0f ) );
	collider->SetCapsule( 0.5f, 2.0f );
	EXPECT_FLOAT_EQ( collider->GetCollider().GetRadius(), 1.0f );
	EXPECT_FLOAT_EQ( static_cast<const CapsuleCollider&>( collider->GetCollider() ).GetHalfHeight(), 2.0f );
	collider->SetCylinder( 0.5f, 2.0f );
	EXPECT_EQ( collider->GetCollider().GetType(), ColliderType::Cylinder );
	EXPECT_FLOAT_EQ( static_cast<const CylinderCollider&>( collider->GetCollider() ).GetCylinder( RigidTransform::V_Identity ).radius, 1.0f );
	EXPECT_FLOAT_EQ( static_cast<const CylinderCollider&>( collider->GetCollider() ).GetHalfHeight(), 3.0f );
	collider->SetSphere( 0.5f );
	EXPECT_FLOAT_EQ( collider->GetCollider().GetRadius(), 1.5f );
}

TEST_F( RigidBodyComponentTests, NoMassOrSizeStillGivesABodyThatMoves )
{
	m_Entity->AddComponent<ColliderComponent>()->SetBox( Vec3::V_Zero );
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	body->SetMass( 0.0f );

	EXPECT_GT( body->GetBody().GetMass(), 0.0f );
	EXPECT_GT( body->GetBody().GetInertia().x, 0.0f );
}

TEST_F( RigidBodyComponentTests, LeavesTheWorldWithItsComponentOrEntity )
{
	m_Entity->AddComponent<RigidBodyComponent>();
	Entity* other = m_Level.CreateEntity( "Other" );
	other->AddComponent<RigidBodyComponent>();
	other->AddComponent<ColliderComponent>();
	EXPECT_EQ( m_Level.GetPhysicsWorld().GetBodies().size(), 2u );

	ASSERT_TRUE( m_Entity->RemoveComponent<RigidBodyComponent>() );
	EXPECT_EQ( m_Level.GetPhysicsWorld().GetBodies().size(), 1u );
	ASSERT_TRUE( m_Level.RemoveEntity( other->GetId() ) );
	EXPECT_TRUE( m_Level.GetPhysicsWorld().GetBodies().empty() );
}

// Note: What Play and Stop do
TEST_F( RigidBodyComponentTests, ASnapshotBringsTheBodyBackAsItWas )
{
	m_Entity->SetPosition( Vec3( 0.0f, 5.0f, 0.0f ) );
	m_Entity->AddComponent<ColliderComponent>()->SetCapsule( 0.25f, 3.0f );
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	body->SetMass( 4.0f );
	body->SetInitialLinearVelocity( Vec3( 1.0f, 2.0f, 3.0f ) );
	body->SetInitialAngularVelocity( Vec3( 0.5f, 0.0f, 0.0f ) );
	const Vec3 inertia = body->GetBody().GetInertia();

	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	for( int i = 0; i < 30; ++i )
	{
		Step();
	}
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );

	ASSERT_EQ( m_Level.GetPhysicsWorld().GetBodies().size(), 1u );
	const RigidBody* restored = m_Level.GetPhysicsWorld().GetBodies()[0];
	EXPECT_EQ( restored->GetType(), BodyType::Dynamic );
	EXPECT_FLOAT_EQ( restored->GetMass(), 4.0f );
	EXPECT_TRUE( IsClose( restored->GetInertia(), inertia, 1e-5f ) );
	EXPECT_TRUE( IsClose( restored->GetCentroid(), Vec3( 0.0f, 5.0f, 0.0f ), 1e-5f ) );

	// Note: It starts again with the ones it had
	const PhysicsWorld& world = m_Level.GetPhysicsWorld();
	EXPECT_TRUE( restored->GetLinearVelocity() == Vec3::V_Zero );
	Step();
	EXPECT_TRUE( IsClose( restored->GetLinearVelocity(), Vec3( 1.0f, 2.0f, 3.0f ) + world.GetGravity() * Scalar( world.GetStepTime() ), 1e-5f ) );
	EXPECT_TRUE( IsClose( restored->GetAngularVelocity(), Vec3( 0.5f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST_F( RigidBodyComponentTests, ItsInitialVelocityIsOnlyForTheFirstStep )
{
	m_Level.GetPhysicsWorld().SetGravity( Vec3::V_Zero );
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	body->SetInitialLinearVelocity( Vec3::V_Right );
	body->SetInitialAngularVelocity( Vec3::V_Up );
	m_Level.Update( UpdateGroup::Always, 1.0f );
	EXPECT_TRUE( body->GetBody().GetLinearVelocity() == Vec3::V_Zero );

	// Note: What pushed it before counts too, like a bullet just fired
	body->GetBody().ApplyImpulse( Vec3::V_Back );
	Step();
	EXPECT_TRUE( IsClose( body->GetBody().GetLinearVelocity(), Vec3::V_Right + Vec3::V_Back, 1e-6f ) );
	EXPECT_TRUE( IsClose( body->GetBody().GetAngularVelocity(), Vec3::V_Up, 1e-6f ) );
	EXPECT_GT( body->GetBody().GetCentroid().x, 0.0f );

	body->GetBody().SetLinearVelocity( Vec3::V_Zero );
	body->GetBody().SetAngularVelocity( Vec3::V_Zero );
	Step();
	EXPECT_TRUE( body->GetBody().GetLinearVelocity() == Vec3::V_Zero );
	EXPECT_TRUE( body->GetBody().GetAngularVelocity() == Vec3::V_Zero );
}

TEST_F( RigidBodyComponentTests, AStaticOneKeepsItsInitialVelocityUntilItCanMove )
{
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	body->SetInitialLinearVelocity( Vec3::V_Right );
	body->SetType( BodyType::Static );
	Step();
	EXPECT_TRUE( body->GetBody().GetLinearVelocity() == Vec3::V_Zero );

	body->SetType( BodyType::Kinematic );
	Step();
	EXPECT_TRUE( body->GetBody().GetLinearVelocity() == Vec3::V_Right );
}

TEST_F( RigidBodyComponentTests, TheColliderFollowsItsBodyOrItsEntity )
{
	m_Level.GetPhysicsWorld().SetGravity( Vec3::V_Zero );
	m_Entity->AddComponent<RigidBodyComponent>();
	m_Entity->AddComponent<ColliderComponent>();
	Entity*                   wall         = m_Level.CreateEntity( "Wall" );
	shared<ColliderComponent> wallCollider = wall->AddComponent<ColliderComponent>();
	auto                      countPairs   = [this]() {
		Step();
		return m_Level.GetPhysicsWorld().GetPairs().size();
	};
	EXPECT_EQ( countPairs(), 1u );

	wall->SetPosition( Vec3( 5.0f, 0.0f, 0.0f ) );
	EXPECT_EQ( countPairs(), 0u );
	m_Entity->SetPosition( Vec3( 4.5f, 0.0f, 0.0f ) );
	EXPECT_EQ( countPairs(), 1u );

	// Note: A collider's center and its entity's scale move it too
	wallCollider->SetLocalPose( RigidTransform( Vec3( 2.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	EXPECT_EQ( countPairs(), 0u );
	wall->SetScale( Vec3( -1.0f, 1.0f, 1.0f ) );
	m_Entity->SetPosition( Vec3( 3.0f, 0.0f, 0.0f ) );
	EXPECT_EQ( countPairs(), 1u );

	// Note: Without its body it is static, and nothing can push either
	ASSERT_TRUE( m_Entity->RemoveComponent<RigidBodyComponent>() );
	EXPECT_EQ( countPairs(), 0u );
	wall->AddComponent<RigidBodyComponent>();
	EXPECT_EQ( countPairs(), 1u );
	ASSERT_TRUE( m_Entity->RemoveComponent<ColliderComponent>() );
	EXPECT_TRUE( m_Level.GetPhysicsWorld().GetPairs().empty() );
}

TEST_F( RigidBodyComponentTests, ASnapshotKeepsTheFlagsAndPairs )
{
	CollisionFlags bodyFlags;
	bodyFlags.types = 1u << 4;
	CollisionFlags floorFlags;
	floorFlags.resolve = 1u << 4;
	m_Entity->AddComponent<ColliderComponent>()->SetCollisionFlags( bodyFlags );
	m_Entity->AddComponent<RigidBodyComponent>();
	m_Level.CreateEntity( "Floor" )->AddComponent<ColliderComponent>()->SetCollisionFlags( floorFlags );

	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	Step();
	EXPECT_EQ( m_Level.GetPhysicsWorld().GetPairs().size(), 1u );

	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	EXPECT_TRUE( m_Level.GetPhysicsWorld().GetPairs().empty() );
	Step();
	ASSERT_EQ( m_Level.GetPhysicsWorld().GetPairs().size(), 1u );
	const ColliderPair& pair = m_Level.GetPhysicsWorld().GetPairs()[0];
	EXPECT_EQ( Max( pair.first->GetCollisionFlags().types, pair.second->GetCollisionFlags().types ), 1u << 4 );
}

// Note: A collider without a body is the floor. The second box bounces as it is the only one with restitution
TEST_F( RigidBodyComponentTests, EntitiesLandOnOthersAlsoAfterASnapshot )
{
	Entity* floor = m_Level.CreateEntity( "Floor" );
	floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );
	floor->AddComponent<ColliderComponent>()->SetBox( Vec3( 20.0f, 1.0f, 20.0f ) );

	Entity* bouncy = m_Level.CreateEntity( "Bouncy" );
	bouncy->SetPosition( Vec3( 5.0f, 2.0f, 0.0f ) );
	m_Entity->SetPosition( Vec3( 0.0f, 2.0f, 0.0f ) );
	for( Entity* entity : { m_Entity, bouncy } )
	{
		entity->AddComponent<ColliderComponent>()->SetBox( Vec3::V_One );
		entity->AddComponent<RigidBodyComponent>();
	}
	bouncy->GetComponent<ColliderComponent>()->SetFriction( 0.25f );
	bouncy->GetComponent<ColliderComponent>()->SetRestitution( 1.0f );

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
		EXPECT_EQ( bounced->GetComponent<ColliderComponent>()->GetCollider().GetFriction(), 0.25f );

		// Note: Down in 33 steps, and up again in as many
		for( int i = 0; i < 66; ++i )
		{
			Step();
		}
		EXPECT_NEAR( dropped->GetPosition().y, 0.5f, 0.02f );
		EXPECT_GT( bounced->GetPosition().y, 1.7f );
	}
}

TEST_F( RigidBodyComponentTests, BothEntitiesAreToldOnceThePhysicsHasStepped )
{
	Entity* zone = m_Level.CreateEntity( "Zone" );
	zone->AddComponent<ColliderComponent>()->SetCollisionFlags( MakeDetectFlags() );
	shared<ZoneComponent> events = zone->AddComponent<ZoneComponent>();

	m_Entity->AddComponent<ColliderComponent>();
	m_Entity->AddComponent<RigidBodyComponent>();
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

	// Note: Removed inside it, it is told with the next frame's events, and the id finds nothing
	m_Entity->SetPosition( Vec3::V_Zero );
	Step();
	ASSERT_TRUE( m_Level.RemoveEntity( id ) );
	EXPECT_EQ( events->ended.size(), 1u );
	Step();
	EXPECT_EQ( events->started, ( std::vector<u64>{ id, id } ) );
	EXPECT_EQ( events->ended, ( std::vector<u64>{ id, id } ) );
	EXPECT_EQ( m_Level.FindEntity( id ), nullptr );
}

TEST_F( RigidBodyComponentTests, AnEventForAnEntityRemovedByAnotherIsDropped )
{
	std::vector<shared<ZoneComponent>> zones;
	std::vector<u64>                   ids;
	for( int i = 0; i < 2; ++i )
	{
		Entity* zone = m_Level.CreateEntity( "Zone" );
		zone->AddComponent<ColliderComponent>()->SetCollisionFlags( MakeDetectFlags() );
		zones.push_back( zone->AddComponent<ZoneComponent>() );
		ids.push_back( zone->GetId() );
	}
	zones[0]->onStartedFn = [this, &ids]() { m_Level.RemoveEntity( ids[1] ); };

	m_Entity->AddComponent<ColliderComponent>();
	m_Entity->AddComponent<RigidBodyComponent>();
	Step();
	EXPECT_EQ( zones[0]->started.size(), 1u );
	EXPECT_TRUE( zones[1]->started.empty() );
}

TEST_F( RigidBodyComponentTests, QueriesFindAnEntityWhereItWasJustMoved )
{
	m_Entity->AddComponent<ColliderComponent>();
	m_Entity->AddComponent<RigidBodyComponent>()->SetType( BodyType::Kinematic );
	Entity* wall = m_Level.CreateEntity( "Wall" );
	wall->AddComponent<ColliderComponent>();
	m_Entity->SetPosition( Vec3( 30.0f, 0.0f, 0.0f ) );
	wall->SetPosition( Vec3( 60.0f, 0.0f, 0.0f ) );

	const PhysicsWorld& world = m_Level.GetPhysicsWorld();
	const Ray           ray( Vec3( 10.0f, 0.0f, 0.0f ), Vec3::V_Right );
	QueryHit            hit;
	ASSERT_TRUE( world.Raycast( ray, 100.0f, hit ) );
	EXPECT_NEAR( hit.distance, 19.5f, 1e-4f );
	EXPECT_EQ( ColliderComponent::GetEntity( hit.collider ), m_Entity );

	ASSERT_TRUE( m_Entity->RemoveComponent<ColliderComponent>() );
	m_Entity->SetPosition( Vec3::V_Zero );
	ASSERT_TRUE( world.Raycast( ray, 100.0f, hit ) );
	EXPECT_EQ( ColliderComponent::GetEntity( hit.collider ), wall );
	EXPECT_EQ( ColliderComponent::GetEntity( nullptr ), nullptr );
}

TEST_F( RigidBodyComponentTests, ItsColliderHasTheSettingsOfTheComponent )
{
	shared<ColliderComponent> component = m_Entity->AddComponent<ColliderComponent>();
	const Collider&           collider  = component->GetCollider();
	EXPECT_EQ( ColliderComponent::GetEntity( &collider ), m_Entity );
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

	const SphereCollider other;
	EXPECT_EQ( ColliderComponent::GetEntity( &other ), nullptr );
}

TEST_F( RigidBodyComponentTests, AnotherTypeKeepsTheBodyAndTheSettings )
{
	shared<RigidBodyComponent> body      = m_Entity->AddComponent<RigidBodyComponent>();
	shared<ColliderComponent>  component = m_Entity->AddComponent<ColliderComponent>();
	component->SetFriction( 0.1f );
	component->SetSphere( 0.25f );

	const Collider& collider = component->GetCollider();
	EXPECT_EQ( collider.GetType(), ColliderType::Sphere );
	EXPECT_EQ( collider.GetBody(), &body->GetBody() );
	EXPECT_EQ( collider.GetFriction(), 0.1f );
	EXPECT_EQ( ColliderComponent::GetEntity( &collider ), m_Entity );
	EXPECT_EQ( m_Level.GetPhysicsWorld().GetColliders(), std::vector<Collider*>{ const_cast<Collider*>( &collider ) } );

	// Note: Only another size keeps the collider
	component->SetSphere( 0.5f );
	EXPECT_EQ( &component->GetCollider(), &collider );
	EXPECT_EQ( collider.GetRadius(), 0.5f );
}

TEST_F( RigidBodyComponentTests, ASnapshotKeepsEachResponse )
{
	CollisionFlags flags;
	flags.SetResponse( 1u << 31, CollisionResponse::Detect );
	flags.SetResponse( 1u << 5, CollisionResponse::Ignore );
	m_Entity->AddComponent<ColliderComponent>()->SetCollisionFlags( flags );
	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );

	const CollisionFlags& restored = m_Level.GetEntities()[0]->GetComponent<ColliderComponent>()->GetCollider().GetCollisionFlags();
	EXPECT_EQ( restored.resolve, ~( 1u << 31 | 1u << 5 ) );
	EXPECT_EQ( restored.detect, 1u << 31 );
}
