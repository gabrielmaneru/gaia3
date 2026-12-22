#include "../physics/testActors.h"
#include "testHelpers.h"

#include <animation/skeleton.h>
#include <components/animationComponent.h>
#include <components/modelComponent.h>
#include <components/physicsComponent.h>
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
#include <physics/joints/ballJoint.h>
#include <physics/joints/springJoint.h>
#include <scene/level.h>

#include <gtest/gtest.h>

#include <math.h>
#include <vector>

namespace
{
// Note: A model with any bones, as loading one needs the GPU
class BonesComponent : public ModelComponent
{
	RTTI_DECLARE_COMP( BonesComponent, ModelComponent )
public:
	const SkeletonData* GetSkeletonData() const override { return m_Data; }

	void SetSkeletonData( const SkeletonData* data )
	{
		m_Data = data;
		GetOwner()->AssignSkeleton();
	}

private:
	const SkeletonData* m_Data = nullptr;
};
} // namespace

RTTI_DEFINE_COMP( BonesComponent )

static PhysicsActor& GetActor( const PhysicsComponent& component )
{
	return *component.GetOwner()->GetActor();
}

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

	PhysicsComponent& AddRagdoll( const ScaledTransform& transform )
	{
		Entity* entity = m_Level.CreateEntity( "Ragdoll" );
		entity->SetTransform( transform );
		PhysicsComponent& physics = *entity->AddComponent<PhysicsComponent>();
		physics.SetBodyType( BodyType::Dynamic );
		physics.Editor_SetCompound( "humanoid" );
		entity->AddComponent<BonesComponent>()->SetSkeletonData( &m_Asset.skeleton );
		return physics;
	}

	void AddFloor()
	{
		Entity* floor = m_Level.CreateEntity( "Floor" );
		floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );
		floor->AddComponent<PhysicsComponent>()->Editor_SetBox( Vec3( 20.0f, 1.0f, 20.0f ) );
	}

	void RunSteps( int steps )
	{
		for( int i = 0; i < steps; ++i )
		{
			m_Level.Update( GetWorld().GetStepTime() );
		}
	}

	PhysicsWorld& GetWorld() { return m_Level.GetPhysicsWorld(); }

	// Note: A point of the model at rest, where its bone has it and where its body has it
	void ExpectBonesOnBodies( PhysicsComponent& component, float tolerance )
	{
		Skeleton rest;
		rest.SetData( m_Asset.skeleton );
		const Entity&   entity   = *component.GetOwner();
		const Skeleton* skeleton = entity.GetSkeleton();
		ASSERT_NE( skeleton, nullptr );
		for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
		{
			const u32  bone = m_Data.bodies[i].bone;
			const Vec3 point( 0.3f, 1.2f, -0.4f );
			const Vec3 byBone = TransformPoint( GetMatrix44FromScaledTransform( entity.GetTransform() ) * skeleton->GetObjectMatrix( bone ) * Inverse( rest.GetObjectMatrix( bone ) ), point );
			const Vec3 byBody = TransformPoint( GetActor( component ).GetInterpolatedBodyPose( i ), point * entity.GetScale() );
			EXPECT_TRUE( IsClose( byBone, byBody, tolerance ) ) << i;
		}
	}

	void ExpectBonesAtRest( PhysicsComponent& component )
	{
		Skeleton rest;
		rest.SetData( m_Asset.skeleton );
		const Skeleton* skeleton = component.GetOwner()->GetSkeleton();
		ASSERT_NE( skeleton, nullptr );
		for( u32 bone = 0; bone < rest.GetBoneCount(); ++bone )
		{
			EXPECT_TRUE( IsClose( skeleton->GetObjectMatrix( bone ), rest.GetObjectMatrix( bone ), 1e-4f ) ) << bone;
		}
	}

	Level        m_Level;
	ModelAsset   m_Asset;
	ColliderData m_Data;
};

TEST_F( MultiBodyTests, AnEntityIsTheSameAsAnActorMadeInCode )
{
	constexpr float      kMass = 74.0f;
	const RigidTransform place( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 20.0f, 40.0f, 10.0f ) ) );
	AddFloor();
	PhysicsComponent& component = AddRagdoll( ScaledTransform( place ) );
	component.SetMass( kMass );
	ASSERT_EQ( GetActor( component ).GetBodyCount(), m_Data.bodies.size() );
	ASSERT_EQ( GetActor( component ).GetJointCount(), m_Data.joints.size() );

	PhysicsWorld world;
	AddActor( world, new_unique<BoxCollider>( Vec3( 10.0f, 0.5f, 10.0f ) ), RigidTransform( Vec3( 0.0f, -0.5f, 0.0f ), Quat::V_Identity ), BodyType::Static );

	unique<CompoundCollider> compound = new_unique<CompoundCollider>();
	std::vector<u32>         bodies;
	for( u32 i = 0; i < m_Data.bodies.size(); ++i )
	{
		for( const ColliderShape& shape : m_Data.bodies[i].shapes )
		{
			RigidTransform   pose;
			unique<Collider> collider = MakeCollider( shape, Vec3::V_One, pose );
			compound->AddShape( std::move( collider ), pose, shape.density );
			bodies.push_back( i );
		}
	}
	PhysicsActor& actor = *world.CreateActor();
	actor.SetMass( kMass );
	actor.SetInterpolatedPose( place );
	actor.SetCollider( std::move( compound ), bodies );
	for( const ColliderJoint& joint : m_Data.joints )
	{
		actor.AddJoint( MakeJoint( joint, &actor, joint.first, &actor, joint.second, actor.GetLocalPose() ) );
	}
	actor.IgnoreOverlaps();

	for( int i = 0; i < 180; ++i )
	{
		RunSteps( 1 );
		world.Update( world.GetStepTime() );
	}
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		EXPECT_FLOAT_EQ( GetActor( component ).GetBody( i ).GetMass(), actor.GetBody( i ).GetMass() ) << i;
		EXPECT_TRUE( IsClose( GetActor( component ).GetBodyCentroid( i ), actor.GetBodyCentroid( i ), 1e-4f ) ) << i;
	}
	EXPECT_LT( GetActor( component ).GetCentroid().y, 0.5f );
}

// Note: So it needs no skeleton until something moves it
TEST_F( MultiBodyTests, TheHumanoidAtRestIsAsBuilt )
{
	ModelData data;
	m_Asset.BuildModelData( data );
	Skeleton skeleton;
	skeleton.SetData( data.skeletonData );
	MatrixPalette palette;
	data.palette.GetPalette( skeleton, palette );
	EXPECT_FALSE( palette.IsEmpty() );
	EXPECT_TRUE( palette.IsIdentity( 1e-4f ) );
}

TEST_F( MultiBodyTests, ItsMassIsSharedByItsBodies )
{
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	component.SetMass( 80.0f );
	float mass = 0.0f;
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		mass += GetActor( component ).GetBody( i ).GetMass();
	}
	EXPECT_NEAR( mass, 80.0f, 1e-3f );
	EXPECT_GT( GetActor( component ).GetBody().GetMass(), 4.0f );
}

TEST_F( MultiBodyTests, EachBoneIsWhereItsBodyIs )
{
	AddFloor();
	const Quat        turn      = GetQuatFromEuler( Vec3( 30.0f, 70.0f, 0.0f ) );
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3( 1.0f, 2.0f, 3.0f ), turn, Vec3( 1.5f, 1.5f, 1.5f ) ) );
	ExpectBonesOnBodies( component, 1e-4f );

	ExpectBonesAtRest( component );

	RunSteps( 90 );
	EXPECT_LT( component.GetOwner()->GetPosition().y, 1.5f );
	ExpectBonesOnBodies( component, 1e-3f );

	// Note: Between two steps too
	m_Level.Update( GetWorld().GetStepTime() * 0.4f );
	ExpectBonesOnBodies( component, 1e-3f );
}

TEST_F( MultiBodyTests, AStretchedOneKeepsItsBonesAndJoints )
{
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3::V_Zero, Quat::V_Identity, Vec3( 2.0f, 1.0f, 1.5f ) ) );
	ExpectBonesOnBodies( component, 1e-4f );
	component.SetLocalPose( RigidTransform( Vec3( 0.5f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) ) );
	for( u32 i = 0; i < GetActor( component ).GetJointCount(); ++i )
	{
		const Joint& joint = GetActor( component ).GetJoint( i );
		EXPECT_TRUE( IsClose( joint.GetFirstWorldFrame().position, joint.GetSecondWorldFrame().position, 1e-5f ) );
	}

	// Note: At rest also with a local pose, as it only moves the collider
	ExpectBonesAtRest( component );
}

TEST_F( MultiBodyTests, TheEntityTakesAllItsBodiesWithItAsTheyAre )
{
	AddFloor();
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity, Vec3::V_One ) );
	RunSteps( 60 );
	std::vector<RigidTransform> before;
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		before.push_back( Inverse( GetActor( component ).GetBodyPose( 0 ) ) * GetActor( component ).GetBodyPose( i ) );
	}

	component.GetOwner()->SetPosition( Vec3( 5.0f, 6.0f, 7.0f ) );
	component.GetOwner()->SetRotation( GetQuatFromEuler( Vec3( 10.0f, 80.0f, 30.0f ) ) );
	EXPECT_TRUE( IsClose( GetActor( component ).GetInterpolatedBodyPose( 0 ).position, Vec3( 5.0f, 6.0f, 7.0f ), 1e-4f ) );
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		const RigidTransform after = Inverse( GetActor( component ).GetBodyPose( 0 ) ) * GetActor( component ).GetBodyPose( i );
		EXPECT_TRUE( IsClose( after.position, before[i].position, 5e-3f ) ) << i;
	}
}

TEST_F( MultiBodyTests, ItStartsMovingAsOneSolid )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	const Vec3        centroid  = GetActor( component ).GetCentroid();
	const Vec3        linear( 1.0f, 2.0f, 3.0f );
	const Vec3        angular( 0.0f, 0.0f, 2.0f );
	GetActor( component ).SetVelocity( linear, angular );
	std::vector<Vec3> velocities;
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		EXPECT_TRUE( IsClose( GetActor( component ).GetBodyVelocityAt( i, centroid ), linear, 1e-4f ) ) << i;
		velocities.push_back( GetActor( component ).GetBodyLinearVelocity( i ) );
	}

	// Note: The same from its initial ones, which wait for the first step
	GetActor( component ).SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
	component.SetInitialLinearVelocity( linear );
	component.SetInitialAngularVelocity( angular );
	RunSteps( 1 );
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		EXPECT_TRUE( IsClose( GetActor( component ).GetBodyLinearVelocity( i ), velocities[i], 0.1f ) ) << i;
	}
	RunSteps( 59 );
	EXPECT_TRUE( IsClose( GetActor( component ).GetCentroid(), centroid + linear, 2e-2f ) );
}

// Note: In several poses of a fall, with the velocity it brings
TEST_F( MultiBodyTests, APushMovesTheWholeAsOneSolid )
{
	GetWorld().SetCanSleep( false );
	AddFloor();
	PhysicsActor& actor        = GetActor( AddRagdoll( ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 60.0f, 20.0f, 0.0f ) ), Vec3::V_One ) ) );
	const auto    getTurningFn = [&actor]() {
		Vec3 momentum = Vec3::V_Zero;
		for( u32 i = 0; i < actor.GetBodyCount(); ++i )
		{
			const RigidBody& body = actor.GetBody( i );
			const Quat       axes = actor.GetBodyPose( i ).rotation * body.GetInertiaAxes();
			momentum += axes.Rotate( axes.Inverse().Rotate( actor.GetBodyAngularVelocity( i ) ) * body.GetInertia() );
			momentum += Cross( actor.GetBodyCentroid( i ) - actor.GetCentroid(), actor.GetBodyLinearVelocity( i ) * Scalar( body.GetMass() ) );
		}
		return momentum;
	};

	actor.SetMass( 75.0f );
	const Vec3  impulse( 30.0f, 10.0f, -20.0f );
	const float mass = actor.GetMass();
	const u32   last = actor.GetBodyCount() - 1;
	for( int pose = 0; pose < 6; ++pose )
	{
		SCOPED_TRACE( pose );
		RunSteps( 15 );
		const Vec3        hand    = actor.GetBodyCentroid( last );
		const Vec3        added   = Cross( hand - actor.GetCentroid(), impulse );
		const Vec3        linear  = actor.GetLinearVelocity();
		const Vec3        turning = getTurningFn();
		std::vector<Vec3> between;
		for( u32 i = 0; i < actor.GetJointCount(); ++i )
		{
			const Joint& joint = actor.GetJoint( i );
			const Vec3   place = joint.GetSecondWorldFrame().position;
			between.push_back( actor.GetBodyVelocityAt( joint.GetSecond()->GetIndex(), place ) - actor.GetBodyVelocityAt( joint.GetFirst()->GetIndex(), place ) );
		}

		actor.ApplyImpulseAt( impulse, hand );
		EXPECT_TRUE( IsClose( actor.GetLinearVelocity(), linear + impulse / Scalar( mass ), 1e-3f ) );
		EXPECT_TRUE( IsClose( getTurningFn(), turning + added, 0.02f ) );
		for( u32 i = 0; i < actor.GetJointCount(); ++i )
		{
			// Note: No joint has to do anything about it
			const Joint& joint = actor.GetJoint( i );
			const Vec3   place = joint.GetSecondWorldFrame().position;
			EXPECT_TRUE( IsClose( actor.GetBodyVelocityAt( joint.GetSecond()->GetIndex(), place ) - actor.GetBodyVelocityAt( joint.GetFirst()->GetIndex(), place ), between[i], 2e-3f ) ) << i;
		}
	}

	// Note: A force for as long as a step, in the air
	GetWorld().SetGravity( Vec3::V_Zero );
	actor.SetInterpolatedPose( RigidTransform( Vec3( 0.0f, 10.0f, 0.0f ), actor.GetPose().rotation ) );
	actor.SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
	RunSteps( 1 );
	const Vec3 linear  = actor.GetLinearVelocity();
	const Vec3 turning = getTurningFn();
	const Vec3 hand    = actor.GetBodyCentroid( last );
	const Vec3 added   = Cross( hand - actor.GetCentroid(), impulse );
	actor.AddForceAt( impulse / Scalar( GetWorld().GetStepTime() ), hand );
	RunSteps( 1 );
	EXPECT_TRUE( IsClose( actor.GetLinearVelocity(), linear + impulse / Scalar( mass ), 1e-2f ) );
	EXPECT_TRUE( IsClose( getTurningFn(), turning + added, added.Length() * 0.02f ) );
}

// Note: Almost 50 turns a second. Its joints pushed it ever faster, until it had no valid pose
TEST_F( MultiBodyTests, ARagdollThatSpinsVeryFastDoesntBlowUp )
{
	for( int run = 0; run < 8; ++run )
	{
		SCOPED_TRACE( run );
		const Quat    rotation = GetQuatFromEuler( Vec3( 60.0f, 17.0f * static_cast<float>( run ), 5.0f * static_cast<float>( run ) ) );
		PhysicsActor& actor    = GetActor( AddRagdoll( ScaledTransform( Vec3::V_Zero, rotation, Vec3::V_One ) ) );
		actor.SetMass( 75.0f );
		RunSteps( 10 );
		actor.SetVelocity( Vec3::V_Zero, Vec3( 300.0f, 150.0f, -90.0f ) );
		RunSteps( 60 );
		for( u32 i = 0; i < actor.GetBodyCount(); ++i )
		{
			EXPECT_LT( actor.GetBodyLinearVelocity( i ).Length(), 200.0f ) << i;
			EXPECT_LT( actor.GetBodyCentroid( i ).Distance( actor.GetCentroid() ), 2.0f ) << i;
		}
		m_Level.ClearEntities();
	}
}

TEST_F( MultiBodyTests, ACapsuleThatBecomesARagdollKeepsItsSpeed )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	const RigidBody*  first     = &GetActor( component ).GetBody();
	component.Editor_SetCapsule( 0.3f, 1.8f );
	EXPECT_EQ( GetActor( component ).GetBodyCount(), 1u );
	EXPECT_EQ( GetActor( component ).GetJointCount(), 0u );
	EXPECT_EQ( GetWorld().GetBodies().size(), 1u );
	EXPECT_TRUE( GetWorld().GetJoints().empty() );
	EXPECT_FALSE( GetActor( component ).MovesBones() );
	EXPECT_EQ( component.GetOwner()->GetSkeleton(), nullptr );
	EXPECT_FLOAT_EQ( GetActor( component ).GetBody().GetMass(), 1.0f );

	component.SetInitialLinearVelocity( Vec3( 0.0f, 0.0f, -4.0f ) );
	RunSteps( 10 );
	component.Editor_SetCompound( "humanoid" );
	EXPECT_EQ( &GetActor( component ).GetBody(), first );
	ASSERT_EQ( GetActor( component ).GetBodyCount(), m_Data.bodies.size() );
	RunSteps( 1 );
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		EXPECT_TRUE( IsClose( GetActor( component ).GetBodyLinearVelocity( i ), Vec3( 0.0f, 0.0f, -4.0f ), 1e-2f ) ) << i;
	}
}

TEST_F( MultiBodyTests, RemovingItLeavesNothingInTheWorld )
{
	Entity& entity = *AddRagdoll( ScaledTransform() ).GetOwner();
	RunSteps( 5 );
	EXPECT_EQ( GetWorld().GetJoints().size(), m_Data.joints.size() );
	ASSERT_TRUE( entity.RemoveComponent<PhysicsComponent>() );
	EXPECT_TRUE( GetWorld().GetBodies().empty() );
	EXPECT_TRUE( GetWorld().GetJoints().empty() );
	RunSteps( 2 );

	AddRagdoll( ScaledTransform() );
	RunSteps( 2 );
	m_Level.ClearEntities();
	EXPECT_TRUE( GetWorld().GetBodies().empty() );
}

TEST_F( MultiBodyTests, AJointToOneOfItsBodiesHoldsThroughItsChanges )
{
	constexpr u32     kBody     = 5;
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	PhysicsActor&     ragdoll   = GetActor( component );
	Entity&           entity    = *m_Level.CreateEntity( "Prop" );
	PhysicsComponent& prop      = *entity.AddComponent<PhysicsComponent>();
	prop.SetBodyType( BodyType::Dynamic );
	prop.SetMass( 0.5f );

	// Note: Or the limbs next to it would push it out of its place
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Ignore );
	prop.SetCollisionFlags( flags );
	entity.SetPosition( ragdoll.GetBodyCentroid( kBody ) );

	const RigidTransform place( entity.GetPosition(), Quat::V_Identity );
	const BallJoint&     joint = ragdoll.AddChild( *entity.GetActor(), new_unique<BallJoint>( &ragdoll, kBody, entity.GetActor(), 0, GetPlaceForJoint( &ragdoll, nullptr, place ) ) );
	RunSteps( 30 );
	EXPECT_LT( ( joint.GetSecondWorldFrame().position - joint.GetFirstWorldFrame().position ).Length(), 0.01f );

	component.GetOwner()->SetScale( Vec3::V_One * Scalar( 1.5f ) );
	component.Editor_SetCompound( "humanoid" );
	EXPECT_EQ( entity.GetActor()->GetParent(), &ragdoll );
	EXPECT_EQ( joint.GetFirst(), &ragdoll.GetBody( kBody ) );
	EXPECT_EQ( GetWorld().GetJoints().size(), m_Data.joints.size() + 1 );
	RunSteps( 60 );
	EXPECT_LT( ( joint.GetSecondWorldFrame().position - joint.GetFirstWorldFrame().position ).Length(), 0.01f );

	component.Editor_SetCapsule( 0.3f, 1.8f );
	EXPECT_EQ( entity.GetActor()->GetParent(), nullptr );
	EXPECT_TRUE( GetWorld().GetJoints().empty() );
	RunSteps( 2 );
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
			EXPECT_TRUE( IsClose( body->GetActor()->GetBodyPose( body->GetIndex() ).position, Vec3( 0.0f, 3.0f, 0.0f ), 1e-5f ) );
		}
		RunSteps( 30 );
		for( const RigidBody* body : GetWorld().GetBodies() )
		{
			const Vec3 centroid = body->GetActor()->GetBodyCentroid( body->GetIndex() );
			if( run == 0 )
			{
				first.push_back( centroid );
				continue;
			}
			EXPECT_TRUE( Contains( first, centroid ) );
		}
	}
}

TEST_F( MultiBodyTests, AStaticOrKinematicOneStaysTogether )
{
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	component.SetBodyType( BodyType::Static );
	RunSteps( 10 );
	EXPECT_TRUE( component.GetOwner()->GetPosition() == Vec3::V_Zero );
	component.SetBodyType( BodyType::Kinematic );
	GetActor( component ).SetVelocity( Vec3::V_Right, Vec3( 0.0f, 1.0f, 0.0f ) );
	RunSteps( 30 );
	ExpectBonesOnBodies( component, 1e-3f );
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		EXPECT_TRUE( GetActor( component ).GetBodyAngularVelocity( i ) == Vec3( 0.0f, 1.0f, 0.0f ) );
	}
}

TEST_F( MultiBodyTests, ARayFindsTheBodyItHits )
{
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	AddFloor();
	RunSteps( 40 );
	PhysicsActor& actor = GetActor( component );
	for( u32 i = 0; i < actor.GetBodyCount(); ++i )
	{
		const Vec3 above = actor.GetBodyCentroid( i ) + Vec3( 0.0f, 5.0f, 0.0f );
		QueryHit   hit;
		ASSERT_TRUE( GetWorld().Raycast( Ray( above, Vec3::V_Down ), 10.0f, hit ) );
		EXPECT_EQ( hit.actor, &actor );
		EXPECT_EQ( Entity::FromActor( hit.actor ), component.GetOwner() );

		// Note: The nearest of its shapes, each one where its body is
		float nearest = 10.0f;
		u32   found   = 0;
		for( u32 shape = 0; shape < actor.GetShapeCount(); ++shape )
		{
			RayHit shapeHit;
			if( RaycastTransformed( actor.GetCollider().GetShape( shape ), actor.GetBodyPose( actor.GetBodyOfShape( shape ).GetIndex() ) * actor.GetShapePose( shape ), Ray( above, Vec3::V_Down ), nearest, shapeHit ) )
			{
				nearest = shapeHit.distance;
				found   = shape;
			}
		}
		EXPECT_EQ( hit.shape, found );
		EXPECT_NEAR( hit.distance, nearest, 1e-4f );
	}
}

TEST_F( MultiBodyTests, TheCompoundIsWhereItsBodiesAre )
{
	AddFloor();
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 60.0f, 20.0f, 0.0f ) ), Vec3::V_One ) );
	PhysicsActor&     actor     = GetActor( component );
	const float       mass      = actor.GetBody( 3 ).GetMass();
	RunSteps( 45 );

	// Note: Also right after it is moved
	for( int moved = 0; moved < 2; ++moved )
	{
		BoundingBox bounds;
		for( u32 i = 0; i < actor.GetShapeCount(); ++i )
		{
			const RigidTransform byBody     = actor.GetBodyPose( actor.GetBodyOfShape( i ).GetIndex() ) * actor.GetShapePose( i );
			const RigidTransform byCollider = actor.GetCollider().FindShapePose( actor.GetBodyPose( 0 ), i );
			EXPECT_TRUE( IsClose( byBody.position, byCollider.position, 1e-5f ) ) << i;
			EXPECT_NEAR( fabsf( byBody.rotation.Dot( byCollider.rotation ) ), 1.0f, 1e-5f ) << i;
			bounds.Add( GetTransformedBounds( actor.GetCollider().GetShape( i ), byBody ) );
		}
		const BoundingBox found = GetTransformedBounds( actor.GetCollider(), actor.GetBodyPose( 0 ) );
		EXPECT_TRUE( IsClose( found.min, bounds.min, 1e-3f ) );
		EXPECT_TRUE( IsClose( found.max, bounds.max, 1e-3f ) );
		component.GetOwner()->SetPosition( Vec3( 5.0f, 3.0f, -2.0f ) );
	}

	// Note: Bent, each body still has the same shapes
	actor.SetMass( actor.GetMass() );
	EXPECT_FLOAT_EQ( actor.GetBody( 3 ).GetMass(), mass );
}

TEST_F( MultiBodyTests, ARagdollInAZoneIsOneCollision )
{
	struct Listener : public EventListener
	{
		explicit Listener( Entity* entity )
		{
			Subscribe( entity, &Listener::OnStarted );
			Subscribe( entity, &Listener::OnEnded );
		}
		~Listener() { UnsubscribeAll(); }

		void OnStarted( const CollisionStarted& event ) { started.push_back( event.entityId ); }
		void OnEnded( const CollisionEnded& event ) { ended.push_back( event.entityId ); }

		std::vector<u64> started;
		std::vector<u64> ended;
	};

	GetWorld().SetGravity( Vec3::V_Zero );
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	Entity*           zone      = m_Level.CreateEntity( "Zone" );
	CollisionFlags    flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	zone->AddComponent<PhysicsComponent>()->Editor_SetSphere( 3.0f );
	zone->GetComponent<PhysicsComponent>()->SetCollisionFlags( flags );
	Listener onZone( zone );
	Listener onRagdoll( component.GetOwner() );
	RunSteps( 5 );
	EXPECT_EQ( onZone.started, std::vector<u64>{ component.GetOwner()->GetId() } );
	EXPECT_EQ( onRagdoll.started, std::vector<u64>{ zone->GetId() } );

	// Note: Another shape of either is the same collision, and one body is enough
	zone->GetComponent<PhysicsComponent>()->Editor_SetSphere( 0.01f );
	const u32 last = GetActor( component ).GetBodyCount() - 1;
	zone->SetPosition( GetActor( component ).GetBodyCentroid( last ) );
	RunSteps( 1 );
	EXPECT_EQ( onZone.started.size(), 1u );
	EXPECT_TRUE( onZone.ended.empty() );

	zone->SetPosition( Vec3( 0.0f, 20.0f, 0.0f ) );
	RunSteps( 5 );
	EXPECT_EQ( onZone.ended, std::vector<u64>{ component.GetOwner()->GetId() } );
	EXPECT_EQ( onRagdoll.ended, std::vector<u64>{ zone->GetId() } );
}

TEST_F( MultiBodyTests, ARagdollSleepsAndWakesAsOne )
{
	AddFloor();
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity, Vec3::V_One ) );
	RunSteps( 900 );
	ASSERT_EQ( GetWorld().Editor_GetAsleepCount(), m_Data.bodies.size() );
	const ScaledTransform asleep = component.GetOwner()->GetTransform();
	RunSteps( 300 );
	EXPECT_TRUE( component.GetOwner()->GetPosition() == asleep.position );
	EXPECT_TRUE( component.GetOwner()->GetRotation() == asleep.rotation );

	GetActor( component ).ApplyBodyImpulse( GetActor( component ).GetBodyCount() - 1, Vec3( 0.0f, 5.0f, 0.0f ) );
	RunSteps( 1 );
	EXPECT_EQ( GetWorld().Editor_GetAsleepCount(), 0u );
}

TEST_F( MultiBodyTests, ARagdollFarFromTheOriginRestsAsWell )
{
	const Vec3 far( 8192.0f, 0.0f, -8192.0f );
	Entity*    floor = m_Level.CreateEntity( "Floor" );
	floor->SetPosition( far + Vec3( 0.0f, -0.5f, 0.0f ) );
	floor->AddComponent<PhysicsComponent>()->Editor_SetBox( Vec3( 20.0f, 1.0f, 20.0f ) );
	PhysicsActor& actor = GetActor( AddRagdoll( ScaledTransform( far + Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 40.0f, 0.0f, 30.0f ) ), Vec3::V_One ) ) );
	RunSteps( 420 );
	EXPECT_TRUE( actor.IsAsleep() );
	for( u32 i = 0; i < actor.GetJointCount(); ++i )
	{
		EXPECT_LT( actor.GetJoint( i ).GetStretch().Length(), 0.0015f ) << i;
	}
}

// Note: What moves is only its actor
TEST_F( MultiBodyTests, PlacingARagdollDoesntTouchItsBodies )
{
	AddFloor();
	PhysicsActor& actor = GetActor( AddRagdoll( ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 40.0f, 0.0f, 30.0f ) ), Vec3::V_One ) ) );
	RunSteps( 45 );

	std::vector<RigidTransform> places;
	std::vector<Vec3>           velocities;
	for( u32 i = 0; i < actor.GetBodyCount(); ++i )
	{
		places.push_back( actor.GetBody( i ).GetLocalPose() );
		velocities.push_back( actor.GetBodyLinearVelocity( i ) );
	}
	for( int i = 0; i < 100; ++i )
	{
		actor.SetInterpolatedPose( RigidTransform( Vec3( static_cast<float>( i ), 50.0f, 3.0f ), GetQuatFromEuler( Vec3( 10.0f, static_cast<float>( i ) * 7.0f, 0.0f ) ) ) );
	}
	for( u32 i = 0; i < actor.GetBodyCount(); ++i )
	{
		EXPECT_EQ( actor.GetBody( i ).GetLocalPose(), places[i] ) << i;
		EXPECT_TRUE( IsClose( actor.GetBodyLinearVelocity( i ), velocities[i], 1e-3f ) ) << i;
	}
}

TEST_F( MultiBodyTests, ARagdollInTheAirKeepsItsMomentum )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	GetWorld().SetCanSleep( false );
	PhysicsActor& actor = GetActor( AddRagdoll( ScaledTransform() ) );
	RunSteps( 1 );
	actor.SetVelocity( Vec3( 0.5f, 1.0f, -0.25f ), Vec3( 1.0f, 2.0f, 0.5f ) );

	// Note: Around the center of mass of the whole
	const auto getTurningFn = [&actor]() {
		Vec3 momentum = Vec3::V_Zero;
		for( u32 i = 0; i < actor.GetBodyCount(); ++i )
		{
			const RigidBody& body = actor.GetBody( i );
			const Quat       axes = actor.GetBodyPose( i ).rotation * body.GetInertiaAxes();
			momentum += axes.Rotate( axes.Inverse().Rotate( actor.GetBodyAngularVelocity( i ) ) * body.GetInertia() );
			momentum += Cross( actor.GetBodyCentroid( i ) - actor.GetCentroid(), actor.GetBodyLinearVelocity( i ) * Scalar( body.GetMass() ) );
		}
		return momentum;
	};
	const Vec3 start   = actor.GetCentroid();
	const Vec3 turning = getTurningFn();
	RunSteps( 1200 );
	EXPECT_TRUE( IsClose( actor.GetCentroid() - start, Vec3( 10.0f, 20.0f, -5.0f ), 0.05f ) );

	// Note: Its joints take a bit of it
	EXPECT_LT( ( getTurningFn() - turning ).Length(), 0.04f * turning.Length() );
}

TEST_F( MultiBodyTests, WhetherItsBodiesCollideIsSaved )
{
	EXPECT_TRUE( GetActor( AddRagdoll( ScaledTransform() ) ).SelfCollides() );
	LevelSnapshot snapshot;
	m_Level.GetEntities()[0]->GetComponent<PhysicsComponent>()->SetSelfCollides( false );
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	EXPECT_FALSE( m_Level.GetEntities()[0]->GetActor()->SelfCollides() );
}

TEST_F( MultiBodyTests, WhetherItCanSleepIsSaved )
{
	AddFloor();
	AddRagdoll( ScaledTransform() ).SetCanSleep( false );
	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	RunSteps( 900 );
	EXPECT_EQ( GetWorld().GetBodies().size(), m_Data.bodies.size() + 1 );
	EXPECT_EQ( GetWorld().Editor_GetAsleepCount(), 0u );
}

// Note: As the inspector and the gizmo do it
TEST_F( MultiBodyTests, ChangingTheFloorsEntityWakesWhatIsOnIt )
{
	Entity* floor = m_Level.CreateEntity( "Floor" );
	floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );
	PhysicsComponent& floorCollider = *floor->AddComponent<PhysicsComponent>();
	floorCollider.Editor_SetBox( Vec3( 20.0f, 1.0f, 20.0f ) );
	Entity* box = m_Level.CreateEntity( "Box" );
	box->SetPosition( Vec3( 0.0f, 0.5f, 0.0f ) );
	PhysicsComponent& boxPhysics = *box->AddComponent<PhysicsComponent>();
	boxPhysics.SetBodyType( BodyType::Dynamic );
	const RigidBody& body = GetActor( boxPhysics ).GetBody();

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
			boxPhysics.SetRestitution( 0.1f );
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

TEST_F( MultiBodyTests, ASleepingRagdollHasItsBonesInANewModel )
{
	AddFloor();
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity, Vec3::V_One ) );
	Entity&           entity    = *component.GetOwner();
	RunSteps( 900 );
	ASSERT_EQ( GetWorld().Editor_GetAsleepCount(), m_Data.bodies.size() );
	ExpectBonesOnBodies( component, 1e-3f );
	const Skeleton* skeleton = entity.GetSkeleton();
	BonesComponent& bones    = *entity.GetComponent<BonesComponent>();

	// Note: At once, as nothing updates it while paused
	const SkeletonData copy = m_Asset.skeleton;
	bones.SetSkeletonData( &copy );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	EXPECT_EQ( skeleton->GetData(), &copy );
	ExpectBonesOnBodies( component, 1e-3f );

	// Note: One with fewer bones, and one without any
	SkeletonData small;
	small.bones.push_back( BoneData{ "Only" } );
	bones.SetSkeletonData( &small );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	EXPECT_EQ( skeleton->GetBoneCount(), 1u );
	RunSteps( 2 );
	bones.SetSkeletonData( nullptr );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	RunSteps( 2 );
	bones.SetSkeletonData( &m_Asset.skeleton );
	ExpectBonesOnBodies( component, 1e-3f );
}

TEST_F( MultiBodyTests, TheSkeletonChangesHandsInItsPose )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	Entity& entity = *m_Level.CreateEntity( "Animated" );
	entity.AddComponent<BonesComponent>()->SetSkeletonData( &m_Asset.skeleton );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();
	const Skeleton*     skeleton  = entity.GetSkeleton();
	ASSERT_NE( skeleton, nullptr );

	// Note: An animation alone poses it at once
	SkeletonPose pose      = m_Asset.skeleton.GetRestPose();
	pose.bones[0].position = Vec3( 1.0f, 2.0f, 3.0f );
	animation.SetPose( pose );
	EXPECT_EQ( skeleton->GetPose().bones[0].position, pose.bones[0].position );

	// Note: A capsule takes it as it is, and shows exactly the animation
	PhysicsComponent& component = *entity.AddComponent<PhysicsComponent>();
	component.SetBodyType( BodyType::Dynamic );
	component.Editor_SetCapsule( 0.3f, 1.8f );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	EXPECT_EQ( skeleton->GetPose().bones[0].position, pose.bones[0].position );
	pose.bones[0].position = Vec3( 4.0f, 5.0f, 6.0f );
	animation.SetPose( pose );
	RunSteps( 1 );
	Skeleton alone;
	alone.SetData( m_Asset.skeleton );
	alone.SetPose( pose );
	for( u32 bone = 0; bone < alone.GetBoneCount(); ++bone )
	{
		EXPECT_TRUE( IsClose( skeleton->GetObjectMatrix( bone ), alone.GetObjectMatrix( bone ), 1e-7f ) ) << bone;
	}

	// Note: A ragdoll starts at rest, whatever the animation says
	component.Editor_SetCompound( "humanoid" );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	ExpectBonesAtRest( component );
	GetActor( component ).SetBodyLinearVelocity( 1, Vec3::V_Right );
	animation.SetPose( pose );
	RunSteps( 20 );
	ExpectBonesOnBodies( component, 1e-3f );

	// Note: Back to the animation as the ragdoll left it
	const Matrix44 last = skeleton->GetObjectMatrix( m_Data.bodies[1].bone );
	ASSERT_TRUE( entity.RemoveComponent<PhysicsComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	EXPECT_TRUE( IsClose( skeleton->GetObjectMatrix( m_Data.bodies[1].bone ), last, 1e-7f ) );
	ASSERT_TRUE( entity.RemoveComponent<AnimationComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
}

TEST_F( MultiBodyTests, AnEntityHasASkeletonOnlyWhileSomethingMovesIt )
{
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	Entity&           entity    = *component.GetOwner();
	const Skeleton*   skeleton  = entity.GetSkeleton();
	ASSERT_NE( skeleton, nullptr );

	// Note: The bodies still need it without the animation
	entity.AddComponent<AnimationComponent>();
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	ASSERT_TRUE( entity.RemoveComponent<AnimationComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );

	// Note: One body doesn't, only the animation
	component.Editor_SetCapsule( 0.3f, 1.8f );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	entity.AddComponent<AnimationComponent>();
	EXPECT_NE( entity.GetSkeleton(), nullptr );
	RunSteps( 2 );
	ASSERT_TRUE( entity.RemoveComponent<AnimationComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );

	component.Editor_SetCompound( "humanoid" );
	EXPECT_NE( entity.GetSkeleton(), nullptr );
	ASSERT_TRUE( entity.RemoveComponent<BonesComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	RunSteps( 2 );
	entity.AddComponent<BonesComponent>()->SetSkeletonData( &m_Asset.skeleton );
	EXPECT_NE( entity.GetSkeleton(), nullptr );
	ASSERT_TRUE( entity.RemoveComponent<PhysicsComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	RunSteps( 2 );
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
			ASSERT_TRUE( ColliderAsset::Editor_WriteFile( m_Directory.PathTo( bOverlapping ? "colliders/over.collider" : "colliders/apart.collider" ), data ) );
		}
		ASSERT_TRUE( App::GetSession().Init( "", "", m_Directory.GetPath() ) );
		m_Level.GetPhysicsWorld().SetGravity( Vec3::V_Zero );
	}
	void TearDown() override
	{
		m_Level.ClearEntities();
		App::GetSession().Shutdown();
	}

	PhysicsComponent& Add( const char* colliderName )
	{
		Entity*           entity  = m_Level.CreateEntity( colliderName );
		PhysicsComponent& physics = *entity->AddComponent<PhysicsComponent>();
		physics.SetBodyType( BodyType::Dynamic );
		physics.Editor_SetCompound( colliderName );
		return physics;
	}

	void RunSteps( int steps )
	{
		for( int i = 0; i < steps; ++i )
		{
			m_Level.Update( m_Level.GetPhysicsWorld().GetStepTime() );
		}
	}

	ScopedTempDir m_Directory;
	Level         m_Level;
};

TEST_F( TwoBoxesTests, ThoseThatOverlapAtRestNeverPushEachOther )
{
	PhysicsComponent& component = Add( "over" );
	RunSteps( 30 );
	EXPECT_TRUE( m_Level.GetPhysicsWorld().GetPairs().empty() );
	EXPECT_TRUE( GetActor( component ).GetBodyPose( 1 ) == GetActor( component ).GetBodyPose( 0 ) );

	// Note: Again once they are made apart
	component.Editor_SetCompound( "apart" );
	GetActor( component ).SetBodyLinearVelocity( 1, Vec3( -3.0f, 0.0f, 0.0f ) );
	RunSteps( 60 );
	EXPECT_LT( GetActor( component ).GetBodyLinearVelocity( 0 ).x, -1.0f );
	EXPECT_GT( GetActor( component ).GetBodyCentroid( 1 ).x - GetActor( component ).GetBodyCentroid( 0 ).x, 0.95f );
}

TEST_F( TwoBoxesTests, AContactIsInTheSpaceOfTheBodyThatTouches )
{
	PhysicsActor& actor = GetActor( Add( "apart" ) );

	// Note: Its box is at 2, 0, 0 of the body, so at 2, 1, 0 of the world
	actor.SetBodyPose( 1, RigidTransform( Vec3( 2.0f, -1.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) );
	PhysicsActor& wall = AddActor( m_Level.GetPhysicsWorld(), new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ), RigidTransform( Vec3( 2.99f, 1.0f, 0.0f ), Quat::V_Identity ), BodyType::Static );
	RunSteps( 1 );

	// Note: To the right in the world, which is down for the turned box
	ASSERT_EQ( m_Level.GetPhysicsWorld().GetContacts().size(), 1u );
	const Contact& contact = m_Level.GetPhysicsWorld().GetContacts()[0];
	ASSERT_EQ( contact.first, &actor.GetBody( 1 ) );
	EXPECT_TRUE( IsClose( contact.manifold.normal, Vec3( 0.0f, -1.0f, 0.0f ), 1e-4f ) );
	ASSERT_EQ( contact.manifold.pointCount, 4u );
	for( u32 i = 0; i < contact.manifold.pointCount; ++i )
	{
		EXPECT_NEAR( contact.manifold.points[i].position.y, -0.495f, 1e-4f );
		EXPECT_NEAR( fabsf( contact.manifold.points[i].position.x - 2.0f ), 0.5f, 1e-4f );
		EXPECT_NEAR( fabsf( contact.manifold.points[i].position.z ), 0.5f, 1e-4f );
	}
	m_Level.GetPhysicsWorld().DestroyActor( &wall );
}

TEST_F( TwoBoxesTests, AJointFromOutsideStaysWithTheFirstBody )
{
	PhysicsComponent& component = Add( "apart" );
	GetActor( component ).AddJoint( MakeJointAt<SpringJoint>( nullptr, &GetActor( component ), Vec3( 0.0f, 2.0f, 0.0f ), Vec3::V_Zero ) );
	component.GetOwner()->SetScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	EXPECT_EQ( GetActor( component ).GetJointCount(), 1u );
	EXPECT_EQ( GetActor( component ).GetBodyCount(), 2u );
	EXPECT_TRUE( IsClose( GetActor( component ).GetBodyCentroid( 1 ), Vec3( 4.0f, 0.0f, 0.0f ), 1e-5f ) );
}
