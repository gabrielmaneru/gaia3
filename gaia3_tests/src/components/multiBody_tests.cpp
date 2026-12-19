#include "testHelpers.h"

#include <components/colliderComponent.h>
#include <components/rigidBodyComponent.h>
#include <core/app.h>
#include <core/containers.h>
#include <gfx/model/modelAsset.h>
#include <gfx/model/utils/fbxFile.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/colliderAsset.h>
#include <physics/contacts/contacts.h>
#include <physics/joints/springJoint.h>
#include <scene/level.h>

#include <gtest/gtest.h>

#include <vector>

// Entities with several bodies, most of them the humanoid that the labs share
class MultiBodyTests : public testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_TRUE( App::GetSession().Init( "", "", LABS_ASSETS_PATH ) );
		ASSERT_TRUE( FbxFile::Import( LABS_ASSETS_PATH "models/humanoid.fbx", m_Asset ) );
		ASSERT_TRUE( ColliderAsset::ReadFile( LABS_ASSETS_PATH "colliders/humanoid.collider", m_Data ) );
	}
	void TearDown() override
	{
		m_Level.ClearEntities();
		App::GetSession().Shutdown();
	}

	RigidBodyComponent& AddRagdoll( const ScaledTransform& transform )
	{
		Entity* entity = m_Level.CreateEntity( "Ragdoll" );
		entity->SetTransform( transform );
		entity->AddComponent<ColliderComponent>()->SetCompound( "humanoid" );
		return *entity->AddComponent<RigidBodyComponent>();
	}

	void AddFloor()
	{
		Entity* floor = m_Level.CreateEntity( "Floor" );
		floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );
		floor->AddComponent<ColliderComponent>()->SetBox( Vec3( 20.0f, 1.0f, 20.0f ) );
	}

	void RunSteps( int steps )
	{
		for( int i = 0; i < steps; ++i )
		{
			m_Level.Update( UpdateGroup::Game, GetWorld().GetStepTime() );
		}
	}

	PhysicsWorld& GetWorld() { return m_Level.GetPhysicsWorld(); }

	// Note: A point of the model at rest, where its bone has it and where its body has it
	void ExpectBonesOnBodies( RigidBodyComponent& component, float tolerance )
	{
		Skeleton rest;
		rest.Reset( m_Asset.skeleton );
		const Entity&                 entity = *component.GetOwner();
		const std::vector<PlacedBone> placed = component.GetPlacedBones( m_Asset.skeleton );
		ASSERT_EQ( placed.size(), m_Data.bodies.size() );
		for( u32 i = 0; i < component.GetBodyCount(); ++i )
		{
			ASSERT_EQ( placed[i].bone, m_Data.bodies[i].bone );
			const Vec3 point( 0.3f, 1.2f, -0.4f );
			const Vec3 byBone = TransformPoint( GetMatrix44FromScaledTransform( entity.GetTransform() ) * placed[i].matrix * Inverse( rest.GetObjectMatrix( placed[i].bone ) ), point );
			const Vec3 byBody = TransformPoint( component.GetBody( i ).GetInterpolatedPose(), point * entity.GetScale() );
			EXPECT_TRUE( IsClose( byBone, byBody, tolerance ) ) << i;
		}
	}

	Level        m_Level;
	ModelAsset   m_Asset;
	ColliderData m_Data;
};

TEST_F( MultiBodyTests, AnEntityIsTheSameAsItsBodiesAndJointsMadeInCode )
{
	constexpr float      kMass = 74.0f;
	const RigidTransform place( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 20.0f, 40.0f, 10.0f ) ) );
	AddFloor();
	RigidBodyComponent& component = AddRagdoll( ScaledTransform( place ) );
	component.SetMass( kMass );
	ASSERT_EQ( component.GetBodyCount(), m_Data.bodies.size() );
	ASSERT_EQ( component.GetJointCount(), m_Data.joints.size() );

	struct Part
	{
		RigidBody        body;
		CompoundCollider collider;
	};
	PhysicsWorld               world;
	std::vector<unique<Part>>  parts;
	std::vector<unique<Joint>> joints;
	BoxCollider                floor( Vec3( 10.0f, 0.5f, 10.0f ) );
	floor.SetPose( RigidTransform( Vec3( 0.0f, -0.5f, 0.0f ), Quat::V_Identity ) );
	world.AddCollider( &floor );
	float volume = 0.0f;
	for( const ColliderBody& body : m_Data.bodies )
	{
		Part& part = *parts.emplace_back( new_unique<Part>() );
		for( const ColliderShape& shape : body.shapes )
		{
			RigidTransform   pose;
			unique<Collider> collider = MakeCollider( shape, Vec3::V_One, pose );
			part.collider.AddShape( std::move( collider ), pose, shape.density );
		}
		volume += part.collider.GetMassProperties().volume;
	}
	for( const unique<Part>& part : parts )
	{
		const MassProperties properties = part->collider.GetMassProperties();
		part->collider.SetBody( &part->body );
		part->body.SetMassProperties( kMass * ( properties.volume / volume ), properties );
		part->body.Place( place );
		world.AddBody( &part->body );
		world.AddCollider( &part->collider );
	}
	for( const ColliderJoint& joint : m_Data.joints )
	{
		joints.push_back( MakeJoint( joint, &parts[joint.first]->body, &parts[joint.second]->body, place ) );
		world.AddJoint( joints.back().get() );
	}
	for( u64 i = 0; i < parts.size(); ++i )
	{
		for( u64 j = i + 1; j < parts.size(); ++j )
		{
			if( AreTouching( parts[i]->collider, parts[j]->collider ) )
			{
				world.IgnorePair( &parts[i]->body, &parts[j]->body );
			}
		}
	}

	for( int i = 0; i < 180; ++i )
	{
		RunSteps( 1 );
		world.Update( world.GetStepTime() );
	}
	for( u32 i = 0; i < component.GetBodyCount(); ++i )
	{
		EXPECT_FLOAT_EQ( component.GetBody( i ).GetMass(), parts[i]->body.GetMass() ) << i;
		EXPECT_TRUE( IsClose( component.GetBody( i ).GetCentroid(), parts[i]->body.GetCentroid(), 1e-4f ) ) << i;
	}
	EXPECT_LT( component.GetCentroid().y, 0.5f );

	// Note: The joints go with the bodies
	world.RemoveCollider( &floor );
	for( const unique<Part>& part : parts )
	{
		world.RemoveCollider( &part->collider );
		world.RemoveBody( &part->body );
	}
}

TEST_F( MultiBodyTests, ItsMassIsSharedByItsBodies )
{
	RigidBodyComponent& component = AddRagdoll( ScaledTransform() );
	component.SetMass( 80.0f );
	float mass = 0.0f;
	for( u32 i = 0; i < component.GetBodyCount(); ++i )
	{
		mass += component.GetBody( i ).GetMass();
	}
	EXPECT_NEAR( mass, 80.0f, 1e-3f );
	EXPECT_GT( component.GetBody().GetMass(), 4.0f );
}

TEST_F( MultiBodyTests, EachBoneIsWhereItsBodyIs )
{
	AddFloor();
	const Quat          turn      = GetQuatFromEuler( Vec3( 30.0f, 70.0f, 0.0f ) );
	RigidBodyComponent& component = AddRagdoll( ScaledTransform( Vec3( 1.0f, 2.0f, 3.0f ), turn, Vec3( 1.5f, 1.5f, 1.5f ) ) );
	ExpectBonesOnBodies( component, 1e-4f );

	// Note: At rest they are the model's own
	Skeleton rest;
	rest.Reset( m_Asset.skeleton );
	for( const PlacedBone& placed : component.GetPlacedBones( m_Asset.skeleton ) )
	{
		const Vec3 point( 0.1f, 0.2f, 0.3f );
		EXPECT_TRUE( IsClose( TransformPoint( placed.matrix, point ), TransformPoint( rest.GetObjectMatrix( placed.bone ), point ), 1e-4f ) );
	}

	RunSteps( 90 );
	EXPECT_LT( component.GetOwner()->GetPosition().y, 1.5f );
	ExpectBonesOnBodies( component, 1e-3f );

	// Note: Between two steps too
	m_Level.Update( UpdateGroup::Game, GetWorld().GetStepTime() * 0.4f );
	ExpectBonesOnBodies( component, 1e-3f );
}

TEST_F( MultiBodyTests, AStretchedOneKeepsItsBonesAndJoints )
{
	RigidBodyComponent& component = AddRagdoll( ScaledTransform( Vec3::V_Zero, Quat::V_Identity, Vec3( 2.0f, 1.0f, 1.5f ) ) );
	ExpectBonesOnBodies( component, 1e-4f );
	component.GetOwner()->GetComponent<ColliderComponent>()->SetLocalPose( RigidTransform( Vec3( 0.5f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) ) );
	for( u32 i = 0; i < component.GetJointCount(); ++i )
	{
		const Joint& joint = component.GetJoint( i );
		EXPECT_TRUE( IsClose( joint.GetFirstPlace().position, joint.GetSecondPlace().position, 1e-5f ) );
	}

	// Note: At rest also with a local pose, as it only moves the collider
	Skeleton rest;
	rest.Reset( m_Asset.skeleton );
	for( const PlacedBone& placed : component.GetPlacedBones( m_Asset.skeleton ) )
	{
		const Vec3 point( 0.1f, 0.2f, 0.3f );
		EXPECT_TRUE( IsClose( TransformPoint( placed.matrix, point ), TransformPoint( rest.GetObjectMatrix( placed.bone ), point ), 1e-4f ) );
	}
}

TEST_F( MultiBodyTests, TheEntityTakesAllItsBodiesWithItAsTheyAre )
{
	AddFloor();
	RigidBodyComponent& component = AddRagdoll( ScaledTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity, Vec3::V_One ) );
	RunSteps( 60 );
	std::vector<RigidTransform> before;
	for( u32 i = 0; i < component.GetBodyCount(); ++i )
	{
		before.push_back( Inverse( component.GetBody().GetPose() ) * component.GetBody( i ).GetPose() );
	}

	component.GetOwner()->SetPosition( Vec3( 5.0f, 6.0f, 7.0f ) );
	component.GetOwner()->SetRotation( GetQuatFromEuler( Vec3( 10.0f, 80.0f, 30.0f ) ) );
	EXPECT_TRUE( IsClose( component.GetBody().GetInterpolatedPose().position, Vec3( 5.0f, 6.0f, 7.0f ), 1e-4f ) );
	for( u32 i = 0; i < component.GetBodyCount(); ++i )
	{
		const RigidTransform after = Inverse( component.GetBody().GetPose() ) * component.GetBody( i ).GetPose();
		EXPECT_TRUE( IsClose( after.position, before[i].position, 5e-3f ) ) << i;
	}
}

TEST_F( MultiBodyTests, ItStartsMovingAsOneSolid )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	RigidBodyComponent& component = AddRagdoll( ScaledTransform() );
	const Vec3          centroid  = component.GetCentroid();
	const Vec3          linear( 1.0f, 2.0f, 3.0f );
	const Vec3          angular( 0.0f, 0.0f, 2.0f );
	component.SetVelocity( linear, angular );
	std::vector<Vec3> velocities;
	for( u32 i = 0; i < component.GetBodyCount(); ++i )
	{
		const RigidBody& body = component.GetBody( i );
		EXPECT_TRUE( IsClose( body.GetVelocityAt( centroid ), linear, 1e-4f ) ) << i;
		velocities.push_back( body.GetLinearVelocity() );
	}

	// Note: The same from its initial ones, which wait for the first step
	component.SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
	component.SetInitialLinearVelocity( linear );
	component.SetInitialAngularVelocity( angular );
	RunSteps( 1 );
	for( u32 i = 0; i < component.GetBodyCount(); ++i )
	{
		EXPECT_TRUE( IsClose( component.GetBody( i ).GetLinearVelocity(), velocities[i], 0.1f ) ) << i;
	}
	RunSteps( 59 );
	EXPECT_TRUE( IsClose( component.GetCentroid(), centroid + linear, 2e-2f ) );
}

TEST_F( MultiBodyTests, ACapsuleThatBecomesARagdollKeepsItsSpeed )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	RigidBodyComponent& component = AddRagdoll( ScaledTransform() );
	ColliderComponent&  collider  = *component.GetOwner()->GetComponent<ColliderComponent>();
	RigidBody*          first     = &component.GetBody();
	collider.SetCapsule( 0.3f, 1.8f );
	EXPECT_EQ( component.GetBodyCount(), 1u );
	EXPECT_EQ( component.GetJointCount(), 0u );
	EXPECT_EQ( GetWorld().GetBodies().size(), 1u );
	EXPECT_EQ( GetWorld().GetColliders().size(), 1u );
	EXPECT_TRUE( GetWorld().GetJoints().empty() );
	EXPECT_FALSE( component.PosesBones() );
	EXPECT_FLOAT_EQ( component.GetBody().GetMass(), 1.0f );

	component.SetInitialLinearVelocity( Vec3( 0.0f, 0.0f, -4.0f ) );
	RunSteps( 10 );
	collider.SetCompound( "humanoid" );
	EXPECT_EQ( &component.GetBody(), first );
	ASSERT_EQ( component.GetBodyCount(), m_Data.bodies.size() );
	RunSteps( 1 );
	for( u32 i = 0; i < component.GetBodyCount(); ++i )
	{
		EXPECT_TRUE( IsClose( component.GetBody( i ).GetLinearVelocity(), Vec3( 0.0f, 0.0f, -4.0f ), 1e-2f ) ) << i;
	}
}

TEST_F( MultiBodyTests, RemovingAnyPartLeavesNothingInTheWorld )
{
	RigidBodyComponent& component = AddRagdoll( ScaledTransform() );
	Entity&             entity    = *component.GetOwner();
	RunSteps( 5 );
	ASSERT_TRUE( entity.RemoveComponent<RigidBodyComponent>() );
	EXPECT_TRUE( GetWorld().GetBodies().empty() );
	EXPECT_TRUE( GetWorld().GetJoints().empty() );

	// Note: Without bodies they are static, all around the entity
	const ColliderComponent& collider = *entity.GetComponent<ColliderComponent>();
	EXPECT_EQ( GetWorld().GetColliders().size(), m_Data.bodies.size() );
	for( u32 i = 0; i < collider.GetColliderCount(); ++i )
	{
		EXPECT_EQ( collider.GetCollider( i ).GetBody(), nullptr );
		EXPECT_TRUE( IsClose( collider.GetCollider( i ).GetPose().position, entity.GetPosition(), 1e-5f ) );
	}

	entity.AddComponent<RigidBodyComponent>();
	EXPECT_EQ( GetWorld().GetJoints().size(), m_Data.joints.size() );
	ASSERT_TRUE( entity.RemoveComponent<ColliderComponent>() );
	EXPECT_EQ( GetWorld().GetBodies().size(), 1u );
	EXPECT_TRUE( GetWorld().GetJoints().empty() );
	EXPECT_TRUE( GetWorld().GetColliders().empty() );
	RunSteps( 2 );

	AddRagdoll( ScaledTransform() );
	RunSteps( 2 );
	m_Level.ClearEntities();
	EXPECT_TRUE( GetWorld().GetBodies().empty() );
}

// Note: What Play and Stop do
TEST_F( MultiBodyTests, ASnapshotBringsItBackAtRest )
{
	AddRagdoll( ScaledTransform( Vec3( 0.0f, 3.0f, 0.0f ), Quat::V_Identity, Vec3::V_One ) );
	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	std::vector<Vec3> first;
	for( int run = 0; run < 2; ++run )
	{
		ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
		ASSERT_EQ( GetWorld().GetBodies().size(), m_Data.bodies.size() );
		EXPECT_EQ( GetWorld().GetJoints().size(), m_Data.joints.size() );
		for( const RigidBody* body : GetWorld().GetBodies() )
		{
			EXPECT_TRUE( IsClose( body->GetPose().position, Vec3( 0.0f, 3.0f, 0.0f ), 1e-5f ) );
		}
		RunSteps( 30 );
		for( const RigidBody* body : GetWorld().GetBodies() )
		{
			if( run == 0 )
			{
				first.push_back( body->GetCentroid() );
				continue;
			}
			EXPECT_TRUE( Contains( first, body->GetCentroid() ) );
		}
	}
}

TEST_F( MultiBodyTests, AStaticOrKinematicOneStaysTogether )
{
	RigidBodyComponent& component = AddRagdoll( ScaledTransform() );
	component.SetType( BodyType::Static );
	RunSteps( 10 );
	EXPECT_TRUE( component.GetOwner()->GetPosition() == Vec3::V_Zero );
	component.SetType( BodyType::Kinematic );
	component.SetVelocity( Vec3::V_Right, Vec3( 0.0f, 1.0f, 0.0f ) );
	RunSteps( 30 );
	ExpectBonesOnBodies( component, 1e-3f );
	for( u32 i = 0; i < component.GetBodyCount(); ++i )
	{
		EXPECT_TRUE( component.GetBody( i ).GetAngularVelocity() == Vec3( 0.0f, 1.0f, 0.0f ) );
	}
}

TEST_F( MultiBodyTests, QueriesAndDetectionsSayWhichBody )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	RigidBodyComponent&      component = AddRagdoll( ScaledTransform() );
	const ColliderComponent& collider  = *component.GetOwner()->GetComponent<ColliderComponent>();
	for( u32 i = 0; i < collider.GetColliderCount(); ++i )
	{
		EXPECT_EQ( ColliderComponent::GetEntity( &collider.GetCollider( i ) ), component.GetOwner() );
		EXPECT_EQ( ColliderComponent::GetBodyIndex( &collider.GetCollider( i ) ), i );
	}
	EXPECT_EQ( ColliderComponent::GetBodyIndex( nullptr ), 0u );

	// Note: A zone around the last body only
	struct Listener : public EventListener
	{
		explicit Listener( Entity* entity ) { Subscribe( entity, &Listener::OnStarted ); }
		~Listener() { UnsubscribeAll(); }

		void OnStarted( const CollisionStarted& event ) { started.push_back( event ); }

		std::vector<CollisionStarted> started;
	};
	const u32 last = component.GetBodyCount() - 1;
	Entity*   zone = m_Level.CreateEntity( "Zone" );
	zone->SetPosition( component.GetBody( last ).GetCentroid() );
	zone->AddComponent<ColliderComponent>()->SetSphere( 0.001f );
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	zone->GetComponent<ColliderComponent>()->SetCollisionFlags( flags );
	Listener listener( zone );
	RunSteps( 1 );
	ASSERT_EQ( listener.started.size(), 1u );
	EXPECT_EQ( listener.started[0].entityId, component.GetOwner()->GetId() );
	EXPECT_EQ( listener.started[0].ownBody, 0u );
	EXPECT_EQ( listener.started[0].otherBody, last );
}

TEST_F( MultiBodyTests, ARagdollSleepsAndWakesAsOne )
{
	AddFloor();
	RigidBodyComponent& component = AddRagdoll( ScaledTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity, Vec3::V_One ) );
	RunSteps( 900 );
	ASSERT_EQ( GetWorld().GetAsleepCount(), m_Data.bodies.size() );
	const ScaledTransform asleep = component.GetOwner()->GetTransform();
	RunSteps( 300 );
	EXPECT_TRUE( component.GetOwner()->GetPosition() == asleep.position );
	EXPECT_TRUE( component.GetOwner()->GetRotation() == asleep.rotation );

	component.GetBody( component.GetBodyCount() - 1 ).ApplyImpulse( Vec3( 0.0f, 5.0f, 0.0f ) );
	RunSteps( 1 );
	EXPECT_EQ( GetWorld().GetAsleepCount(), 0u );
}

TEST_F( MultiBodyTests, WhetherItCanSleepIsSaved )
{
	AddFloor();
	AddRagdoll( ScaledTransform() ).SetCanSleep( false );
	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	RunSteps( 900 );
	EXPECT_EQ( GetWorld().GetBodies().size(), m_Data.bodies.size() );
	EXPECT_EQ( GetWorld().GetAsleepCount(), 0u );
}

// Note: As the inspector and the gizmo do it
TEST_F( MultiBodyTests, ChangingTheFloorsEntityWakesWhatIsOnIt )
{
	Entity* floor = m_Level.CreateEntity( "Floor" );
	floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );
	ColliderComponent& floorCollider = *floor->AddComponent<ColliderComponent>();
	floorCollider.SetBox( Vec3( 20.0f, 1.0f, 20.0f ) );
	Entity* box = m_Level.CreateEntity( "Box" );
	box->SetPosition( Vec3( 0.0f, 0.5f, 0.0f ) );
	box->AddComponent<ColliderComponent>()->SetBox( Vec3::V_One );
	const RigidBody& body = box->AddComponent<RigidBodyComponent>()->GetBody();

	for( int change = 0; change < 6; ++change )
	{
		RunSteps( 240 );
		ASSERT_TRUE( body.IsAsleep() ) << change;
		switch( change )
		{
		case 0:
			floorCollider.SetFriction( 0.2f );
			break;
		case 1:
			floor->SetScale( Vec3( 0.5f, 1.0f, 0.5f ) );
			break;
		case 2:
			floor->SetRotation( GetQuatFromEuler( Vec3( 0.0f, 10.0f, 0.0f ) ) );
			break;
		case 3:
			box->GetComponent<ColliderComponent>()->SetRestitution( 0.1f );
			break;
		case 4:
			floor->SetPosition( Vec3( 0.0f, -1.5f, 0.0f ) );
			break;
		case 5:
			m_Level.RemoveEntity( floor->GetId() );
			break;
		}
		EXPECT_FALSE( body.IsAsleep() ) << change;
		if( change == 4 )
		{
			RunSteps( 120 );
			EXPECT_NEAR( box->GetPosition().y, -0.5f, 0.02f );
		}
	}
	RunSteps( 60 );
	EXPECT_LT( box->GetPosition().y, -3.0f );
}

// Two boxes without a joint, from a .collider of its own
class TwoBoxesTests : public testing::Test
{
protected:
	void SetUp() override
	{
		for( const bool bOverlapping : { false, true } )
		{
			ColliderData data;
			for( int i = 0; i < 2; ++i )
			{
				ColliderShape shape;
				shape.type          = ColliderType::Box;
				shape.pose.position = Vec3( static_cast<float>( i ) * ( bOverlapping ? 0.5f : 2.0f ), 0.0f, 0.0f );
				data.bodies.emplace_back().shapes.push_back( shape );
			}
			ASSERT_TRUE( ColliderAsset::WriteFile( m_Directory.PathTo( bOverlapping ? "colliders/over.collider" : "colliders/apart.collider" ), data ) );
		}
		ASSERT_TRUE( App::GetSession().Init( "", "", m_Directory.GetPath() ) );
		m_Level.GetPhysicsWorld().SetGravity( Vec3::V_Zero );
	}
	void TearDown() override
	{
		m_Level.ClearEntities();
		App::GetSession().Shutdown();
	}

	RigidBodyComponent& Add( const char* colliderName )
	{
		Entity* entity = m_Level.CreateEntity( colliderName );
		entity->AddComponent<ColliderComponent>()->SetCompound( colliderName );
		return *entity->AddComponent<RigidBodyComponent>();
	}

	void RunSteps( int steps )
	{
		for( int i = 0; i < steps; ++i )
		{
			m_Level.Update( UpdateGroup::Game, m_Level.GetPhysicsWorld().GetStepTime() );
		}
	}

	ScopedTempDir m_Directory;
	Level         m_Level;
};

TEST_F( TwoBoxesTests, ThoseThatOverlapAtRestNeverPushEachOther )
{
	RigidBodyComponent& component = Add( "over" );
	RunSteps( 30 );
	EXPECT_TRUE( m_Level.GetPhysicsWorld().GetPairs().empty() );
	EXPECT_TRUE( component.GetBody( 1 ).GetPose() == component.GetBody( 0 ).GetPose() );

	// Note: Again once they are made apart
	component.GetOwner()->GetComponent<ColliderComponent>()->SetCompound( "apart" );
	component.GetBody( 1 ).SetLinearVelocity( Vec3( -3.0f, 0.0f, 0.0f ) );
	RunSteps( 60 );
	EXPECT_LT( component.GetBody( 0 ).GetLinearVelocity().x, -1.0f );
	EXPECT_GT( component.GetBody( 1 ).GetCentroid().x - component.GetBody( 0 ).GetCentroid().x, 0.95f );
}

TEST_F( TwoBoxesTests, AJointFromOutsideStaysWithTheFirstBody )
{
	RigidBodyComponent& component = Add( "apart" );
	SpringJoint         joint( nullptr, &component.GetBody(), Vec3( 0.0f, 2.0f, 0.0f ), Vec3::V_Zero );
	m_Level.GetPhysicsWorld().AddJoint( &joint );
	component.GetOwner()->SetScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	EXPECT_TRUE( joint.IsInWorld() );
	EXPECT_EQ( component.GetBodyCount(), 2u );
	EXPECT_TRUE( IsClose( component.GetBody( 1 ).GetCentroid(), Vec3( 4.0f, 0.0f, 0.0f ), 1e-5f ) );
	m_Level.ClearEntities();
	EXPECT_FALSE( joint.IsInWorld() );
}
