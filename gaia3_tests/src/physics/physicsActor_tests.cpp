#include "testActors.h"
#include "testAsserts.h"

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/colliderData.h>
#include <physics/joints/ballJoint.h>
#include <physics/joints/springJoint.h>

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <math.h>
#include <string>
#include <vector>

namespace
{
class CountingEntity : public TestPhysicsEntity
{
public:
	void SetPoseFromPhysics( const RigidTransform& newPose ) override
	{
		pose = newPose;
		++poseCount;
	}
	void OnCollisionStarted( u32 body, PhysicsActor& other, u32 otherBody ) override { poseCountAtCollision = poseCount; }

	RigidTransform pose;
	int            poseCount            = 0;
	int            poseCountAtCollision = -1;
};

RigidTransform MakePlace( const Vec3& position )
{
	return RigidTransform( position, Quat::V_Identity );
}

class CollisionEntity : public TestPhysicsEntity
{
public:
	struct Collision
	{
		bool                bStarted  = false;
		u32                 body      = 0;
		const PhysicsActor* other     = nullptr;
		u32                 otherBody = 0;
	};

	void OnCollisionStarted( u32 body, PhysicsActor& other, u32 otherBody ) override { collisions.push_back( { true, body, &other, otherBody } ); }
	void OnCollisionEnded( u32 body, PhysicsActor& other, u32 otherBody ) override { collisions.push_back( { false, body, &other, otherBody } ); }

	std::vector<Collision> collisions;
};

class PhysicsActorTests : public testing::Test
{
protected:
	void Step( int count = 1 )
	{
		for( int i = 0; i < count; ++i )
		{
			m_World.Update( m_World.GetStepTime() );
		}
	}

	PhysicsActor& AddBox( const Vec3& position, BodyType type = BodyType::Dynamic )
	{
		return AddActor( m_World, new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ), MakePlace( position ), type );
	}

	// Note: One inside the other, which has twice the volume
	static std::vector<unique<Collider>> MakeTwoBoxes()
	{
		std::vector<unique<Collider>> colliders;
		colliders.push_back( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ) );
		colliders.push_back( new_unique<BoxCollider>( Vec3( 0.5f, 1.0f, 0.5f ) ) );
		return colliders;
	}

	PhysicsWorld m_World;
};

TEST_F( PhysicsActorTests, StartsWithABodyAndNothingElse )
{
	PhysicsActor& actor = *m_World.CreateActor();
	ASSERT_EQ( m_World.GetActors().size(), 1u );
	EXPECT_EQ( m_World.GetActors()[0].get(), &actor );
	EXPECT_EQ( actor.GetBodyCount(), 1u );
	EXPECT_EQ( actor.GetColliderCount(), 0u );
	EXPECT_EQ( actor.GetJointCount(), 0u );
	EXPECT_EQ( actor.GetBody().GetType(), BodyType::Dynamic );
	EXPECT_EQ( actor.GetBody().GetPose(), RigidTransform() );
	EXPECT_TRUE( m_World.GetColliders().empty() );
}

TEST_F( PhysicsActorTests, DestroyingItLeavesNothingOfIt )
{
	PhysicsActor& floor = AddBox( Vec3::V_Zero, BodyType::Static );
	PhysicsActor& box   = AddBox( Vec3( 0.0f, 0.99f, 0.0f ) );
	box.AddJoint( new_unique<BallJoint>( nullptr, &box.GetBody(), MakePlace( Vec3( 0.0f, 3.0f, 0.0f ) ) ) );
	Step();
	EXPECT_EQ( m_World.GetPairs().size(), 1u );
	EXPECT_EQ( m_World.GetContacts().size(), 1u );
	EXPECT_EQ( m_World.GetIslands().size(), 1u );
	EXPECT_EQ( m_World.GetJoints().size(), 1u );

	m_World.DestroyActor( &box );
	ASSERT_EQ( m_World.GetActors().size(), 1u );
	EXPECT_EQ( m_World.GetActors()[0].get(), &floor );
	EXPECT_EQ( m_World.GetBodies(), std::vector<RigidBody*>{ &floor.GetBody() } );
	EXPECT_EQ( m_World.GetColliders(), std::vector<Collider*>{ &floor.GetCollider() } );
	EXPECT_TRUE( m_World.GetPairs().empty() );
	EXPECT_TRUE( m_World.GetContacts().empty() );
	EXPECT_TRUE( m_World.GetIslands().empty() );
	EXPECT_TRUE( m_World.GetJoints().empty() );
}

TEST_F( PhysicsActorTests, DestroyingItTakesTheJointsOfOthersToIt )
{
	PhysicsActor& first  = AddBox( Vec3::V_Zero );
	PhysicsActor& second = AddBox( Vec3( 3.0f, 0.0f, 0.0f ) );
	second.AddJoint( new_unique<BallJoint>( &first.GetBody(), &second.GetBody(), MakePlace( Vec3( 1.5f, 0.0f, 0.0f ) ) ) );
	Joint& toWorld = second.AddJoint( new_unique<BallJoint>( nullptr, &second.GetBody(), MakePlace( Vec3( 3.0f, 2.0f, 0.0f ) ) ) );
	Step();

	m_World.DestroyActor( &first );
	ASSERT_EQ( second.GetJointCount(), 1u );
	EXPECT_EQ( &second.GetJoint( 0 ), &toWorld );
	Step();
}

TEST_F( PhysicsActorTests, AJointThatHoldsNoneOfItsBodiesAsserts )
{
	PhysicsActor& first  = AddBox( Vec3::V_Zero );
	PhysicsActor& second = AddBox( Vec3( 3.0f, 0.0f, 0.0f ) );
	ExpectAsserts expected( 1 );
	first.AddJoint( new_unique<BallJoint>( nullptr, &second.GetBody(), RigidTransform() ) );
}

TEST_F( PhysicsActorTests, HasABodyForEachColliderAndTheFirstIsAlwaysTheSame )
{
	PhysicsActor&    actor = AddBox( Vec3( 1.0f, 2.0f, 3.0f ) );
	const RigidBody* first = &actor.GetBody();
	actor.SetVelocity( Vec3( 1.0f, 0.0f, 0.0f ), Vec3::V_Zero );

	actor.SetColliders( MakeTwoBoxes() );
	ASSERT_EQ( actor.GetBodyCount(), 2u );
	EXPECT_EQ( &actor.GetBody(), first );
	EXPECT_EQ( m_World.GetColliders().size(), 2u );
	for( u32 i = 0; i < 2; ++i )
	{
		EXPECT_EQ( actor.GetCollider( i ).GetBody(), &actor.GetBody( i ) );
		EXPECT_EQ( actor.GetBody( i ).GetLinearVelocity(), Vec3( 1.0f, 0.0f, 0.0f ) );
		EXPECT_TRUE( IsClose( actor.GetBody( i ).GetPose().position, Vec3( 1.0f, 2.0f, 3.0f ), 1e-6f ) );
	}

	actor.SetCollider( new_unique<SphereCollider>( 0.5f ) );
	EXPECT_EQ( actor.GetBodyCount(), 1u );
	EXPECT_EQ( &actor.GetBody(), first );
	EXPECT_EQ( m_World.GetColliders().size(), 1u );
	Step();
}

TEST_F( PhysicsActorTests, ItsMassIsSharedByVolume )
{
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetMass( 6.0f );
	EXPECT_FLOAT_EQ( actor.GetBody().GetMass(), 6.0f );
	actor.SetColliders( MakeTwoBoxes() );
	EXPECT_FLOAT_EQ( actor.GetBody( 0 ).GetMass(), 2.0f );
	EXPECT_FLOAT_EQ( actor.GetBody( 1 ).GetMass(), 4.0f );

	actor.GetCollider( 0 ).SetShapeSize( { Vec3( 1.0f, 2.0f, 1.0f ) }, Vec3::V_One );
	actor.UpdateShape();
	EXPECT_FLOAT_EQ( actor.GetBody( 0 ).GetMass(), 3.0f );
	EXPECT_FLOAT_EQ( actor.GetBody( 1 ).GetMass(), 3.0f );
}

TEST_F( PhysicsActorTests, ThoseThatOverlapIgnoreEachOtherUntilTheyAreMadeAgain )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetColliders( MakeTwoBoxes() );
	Step();
	EXPECT_EQ( m_World.GetContacts().size(), 1u );

	actor.SetColliders( MakeTwoBoxes() );
	actor.IgnoreOverlaps();
	Step();
	EXPECT_TRUE( m_World.GetContacts().empty() );

	actor.UpdateShape();
	Step();
	EXPECT_EQ( m_World.GetContacts().size(), 1u );
}

TEST_F( PhysicsActorTests, PlacingItTakesAllItsBodiesAsTheyAre )
{
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetColliders( MakeTwoBoxes() );
	actor.GetBody( 1 ).SetInterpolatedPose( MakePlace( Vec3( 2.0f, 0.0f, 0.0f ) ) );

	const RigidTransform pose( Vec3( 0.0f, 5.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );
	const Vec3           expected = TransformPoint( pose, Vec3( 2.0f, 0.0f, 0.0f ) );
	actor.SetInterpolatedPose( pose );
	EXPECT_TRUE( IsClose( actor.GetBody( 0 ).GetPose().position, pose.position, 1e-6f ) );
	EXPECT_TRUE( IsClose( actor.GetBody( 1 ).GetPose().position, expected, 1e-5f ) );

	// Note: Right away, without a step
	QueryHit hit;
	ASSERT_TRUE( m_World.Raycast( Ray( expected + Vec3( 0.0f, 0.0f, 5.0f ), Vec3( 0.0f, 0.0f, -1.0f ) ), 10.0f, hit ) );
	EXPECT_EQ( hit.collider, &actor.GetCollider( 1 ) );
}

TEST_F( PhysicsActorTests, AStaticOnePlacedByItsBodyIsFoundAfterAStep )
{
	PhysicsActor& wall = AddBox( Vec3::V_Zero, BodyType::Static );
	Step();
	wall.GetBody().SetInterpolatedPose( MakePlace( Vec3( 10.0f, 0.0f, 0.0f ) ) );
	Step();

	QueryHit hit;
	EXPECT_FALSE( m_World.Raycast( Ray( Vec3( 0.0f, 5.0f, 0.0f ), Vec3::V_Down ), 10.0f, hit ) );
	ASSERT_TRUE( m_World.Raycast( Ray( Vec3( 10.0f, 5.0f, 0.0f ), Vec3::V_Down ), 10.0f, hit ) );
	EXPECT_EQ( hit.collider, &wall.GetCollider() );
}

TEST_F( PhysicsActorTests, OneThatTurnsStaticStopsWhereItIs )
{
	PhysicsActor& box = AddBox( Vec3::V_Zero );
	box.SetVelocity( Vec3( 5.0f, 0.0f, 0.0f ), Vec3::V_Zero );
	Step( 10 );
	const RigidTransform pose = box.GetBody().GetPose();
	EXPECT_NE( box.GetBody().GetInterpolatedPose(), pose );

	box.SetBodyType( BodyType::Static );
	Step();
	EXPECT_EQ( box.GetBody().GetPose(), pose );
	EXPECT_EQ( box.GetBody().GetInterpolatedPose(), pose );
}

TEST_F( PhysicsActorTests, ItsEntityIsToldItsPoseOnceAFrame )
{
	const RigidTransform local( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );
	CountingEntity       entity;
	PhysicsActor&        actor = AddBox( Vec3::V_Zero );
	actor.SetLocalPose( local );
	actor.SetEntity( &entity );
	actor.SetVelocity( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 2.0f, 0.0f ) );

	// Note: Three steps in one frame
	m_World.Update( m_World.GetStepTime() * 3.0001f );
	EXPECT_EQ( entity.poseCount, 1 );
	EXPECT_EQ( entity.pose, actor.GetInterpolatedPose() );
	const RigidTransform bodyPose = entity.pose * local;
	EXPECT_TRUE( IsClose( bodyPose.position, actor.GetBody().GetInterpolatedPose().position, 1e-5f ) );
	EXPECT_NEAR( fabsf( bodyPose.rotation.Dot( actor.GetBody().GetInterpolatedPose().rotation ) ), 1.0f, 1e-5f );

	// Note: Placing it is the entity's, so it already knows
	actor.SetBodyType( BodyType::Static );
	Step( 2 );
	const int poseCount = entity.poseCount;
	actor.SetInterpolatedPose( MakePlace( Vec3( 5.0f, 0.0f, 0.0f ) ) );
	Step();
	EXPECT_EQ( entity.poseCount, poseCount );
}

TEST_F( PhysicsActorTests, ItsEntityStaysWhereItWasUntilTheStepsAreDone )
{
	m_World.SetGravity( Vec3::V_Zero );
	CountingEntity entity;
	PhysicsActor&  ball = AddActor( m_World, new_unique<SphereCollider>( 0.5f ) );
	ball.SetEntity( &entity );
	ball.SetVelocity( Vec3( 30.0f, 0.0f, 0.0f ), Vec3::V_Zero );
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	// Note: It gets there in the first of the frame's steps
	AddBox( Vec3( 1.3f, 0.0f, 0.0f ), BodyType::Static ).GetCollider().SetCollisionFlags( flags );

	m_World.Update( m_World.GetStepTime() * 3.0001f );
	EXPECT_EQ( entity.poseCountAtCollision, 0 );
	EXPECT_EQ( entity.poseCount, 1 );
}

TEST_F( PhysicsActorTests, OneAsleepTellsItsEntityNothing )
{
	CountingEntity entity;
	AddBox( Vec3( 0.0f, -0.5f, 0.0f ), BodyType::Static );
	PhysicsActor& box = AddBox( Vec3( 0.0f, 0.5f, 0.0f ) );
	box.SetEntity( &entity );
	Step( 180 );
	ASSERT_TRUE( box.GetBody().IsAsleep() );
	const int poseCount = entity.poseCount;
	Step( 60 );
	EXPECT_EQ( entity.poseCount, poseCount );
}

TEST_F( PhysicsActorTests, ItsBodiesMoveTheBonesWithoutAnyEntity )
{
	m_World.SetGravity( Vec3::V_Zero );
	SkeletonData data;
	data.bones.push_back( BoneData{ "First", SkeletonData::kNoParent, ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), Quat(), Vec3::V_One ) } );
	data.bones.push_back( BoneData{ "Second", 0, ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), Quat(), Vec3::V_One ) } );
	data.bones.push_back( BoneData{ "Tip", 1, ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), Quat(), Vec3::V_One ) } );
	unique<Skeleton> skeleton = new_unique<Skeleton>();
	skeleton->SetData( data );
	const Skeleton& bones = *skeleton;

	PhysicsActor& actor = *m_World.CreateActor();
	EXPECT_FALSE( actor.MovesBones() );
	actor.SetColliders( MakeTwoBoxes() );
	actor.IgnoreOverlaps();
	actor.SetBones( { ColliderBody::kNoBone, ColliderBody::kNoBone }, Vec3::V_One );
	EXPECT_FALSE( actor.MovesBones() );
	actor.SetBones( { ColliderBody::kNoBone, 1 }, Vec3::V_One );
	EXPECT_TRUE( actor.MovesBones() );
	actor.SetSkeleton( std::move( skeleton ) );

	// Note: Only the bone of the second body, and the one under it
	actor.GetBody( 1 ).SetLinearVelocity( Vec3::V_Right );
	Step( 60 );
	const Vec3 moved = actor.GetBody( 1 ).GetInterpolatedPose().position;
	EXPECT_GT( moved.x, 0.2f );
	EXPECT_TRUE( IsClose( TransformPoint( bones.GetObjectMatrix( 0 ), Vec3::V_Zero ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( bones.GetObjectMatrix( 1 ), Vec3::V_Zero ), moved + Vec3( 0.0f, 2.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( bones.GetObjectMatrix( 2 ), Vec3::V_Zero ), moved + Vec3( 0.0f, 3.0f, 0.0f ), 1e-5f ) );
}

TEST_F( PhysicsActorTests, StartsAtItsInitialVelocityAsOneSolid )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetColliders( MakeTwoBoxes() );
	actor.IgnoreOverlaps();
	actor.GetBody( 1 ).SetInterpolatedPose( MakePlace( Vec3( 3.0f, 0.0f, 0.0f ) ) );
	actor.SetInitialVelocity( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ) );
	actor.SetBodyType( BodyType::Static );
	Step();
	EXPECT_EQ( actor.GetBody().GetLinearVelocity(), Vec3::V_Zero );

	// Note: The second has twice the mass, so they turn around a point 2 m from the first
	actor.SetBodyType( BodyType::Dynamic );
	Step();
	EXPECT_TRUE( IsClose( actor.GetBody( 0 ).GetLinearVelocity(), Vec3( 1.0f, -2.0f, 0.0f ), 1e-4f ) );
	EXPECT_TRUE( IsClose( actor.GetBody( 1 ).GetLinearVelocity(), Vec3( 1.0f, 1.0f, 0.0f ), 1e-4f ) );

	// Note: Only once
	actor.SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
	Step();
	EXPECT_EQ( actor.GetBody().GetLinearVelocity(), Vec3::V_Zero );
}

// Note: Both can be used without the rest of the engine
TEST( PhysicsFolderTests, NeitherItNorAnimationIncludesTheGame )
{
	int fileCount = 0;
	for( const char* root : { "physics", "animation" } )
	{
		for( const std::filesystem::directory_entry& entry : std::filesystem::recursive_directory_iterator( std::string( GAIA3_ASSETS_PATH "../src/" ) + root ) )
		{
			if( !entry.is_regular_file() )
				continue;

			++fileCount;
			std::ifstream file( entry.path() );
			std::string   line;
			while( std::getline( file, line ) )
			{
				for( const char* folder : { "scene/", "components/", "gfx/", "editor/" } )
				{
					EXPECT_FALSE( line.starts_with( "#include" ) && line.find( folder ) != std::string::npos ) << entry.path() << ": " << line;
				}
			}
		}
	}
	EXPECT_GT( fileCount, 20 );
}

TEST_F( PhysicsActorTests, ItsEntityIsToldWhichBodiesTouch )
{
	m_World.SetGravity( Vec3::V_Zero );
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	std::vector<unique<Collider>> colliders = MakeTwoBoxes();
	for( const unique<Collider>& collider : colliders )
	{
		collider->SetCollisionFlags( flags );
	}

	// Note: Its own two also touch each other, which isn't told
	CollisionEntity entity;
	CollisionEntity ballEntity;
	PhysicsActor&   actor = *m_World.CreateActor();
	actor.SetColliders( std::move( colliders ) );
	actor.SetEntity( &entity );
	PhysicsActor& ball = AddActor( m_World, new_unique<SphereCollider>( 0.2f ), MakePlace( Vec3( 0.0f, 0.9f, 0.0f ) ) );
	ball.SetEntity( &ballEntity );
	Step();
	EXPECT_EQ( m_World.GetDetectedPairs().size(), 2u );
	ASSERT_EQ( entity.collisions.size(), 1u );
	EXPECT_TRUE( entity.collisions[0].bStarted );
	EXPECT_EQ( entity.collisions[0].body, 1u );
	EXPECT_EQ( entity.collisions[0].other, &ball );
	EXPECT_EQ( entity.collisions[0].otherBody, 0u );
	ASSERT_EQ( ballEntity.collisions.size(), 1u );
	EXPECT_EQ( ballEntity.collisions[0].body, 0u );
	EXPECT_EQ( ballEntity.collisions[0].other, &actor );
	EXPECT_EQ( ballEntity.collisions[0].otherBody, 1u );

	m_World.DestroyActor( &actor );
	EXPECT_EQ( entity.collisions.size(), 1u );
	ASSERT_EQ( ballEntity.collisions.size(), 2u );
	EXPECT_FALSE( ballEntity.collisions[1].bStarted );
	EXPECT_EQ( ballEntity.collisions[1].otherBody, 1u );
}

TEST_F( PhysicsActorTests, ACollidersActorIsNullWhenItIsLoose )
{
	EXPECT_EQ( SphereCollider( 1.0f ).GetActor(), nullptr );
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetColliders( MakeTwoBoxes() );
	for( u32 i = 0; i < 2; ++i )
	{
		EXPECT_EQ( actor.GetCollider( i ).GetActor(), &actor );
		EXPECT_EQ( actor.GetCollider( i ).GetBodyIndex(), i );
	}
}

TEST_F( PhysicsActorTests, SettingsReachEveryBody )
{
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetColliders( MakeTwoBoxes() );
	actor.SetBodyType( BodyType::Kinematic );
	actor.SetLockedRotation( true, true, true );
	for( u32 i = 0; i < 2; ++i )
	{
		EXPECT_EQ( actor.GetBody( i ).GetType(), BodyType::Kinematic );
		EXPECT_TRUE( actor.GetBody( i ).HasLockedRotation() );
	}
}
} // namespace
