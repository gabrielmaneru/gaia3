#include "testActors.h"
#include "testAsserts.h"

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/compoundCollider.h>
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
	void OnCollisionStarted( PhysicsActor& other ) override { poseCountAtCollision = poseCount; }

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
		bool                bStarted = false;
		const PhysicsActor* other    = nullptr;
	};

	void OnCollisionStarted( PhysicsActor& other ) override { collisions.push_back( { true, &other } ); }
	void OnCollisionEnded( PhysicsActor& other ) override { collisions.push_back( { false, &other } ); }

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
	static unique<CompoundCollider> MakeTwoBoxes()
	{
		unique<CompoundCollider> boxes = new_unique<CompoundCollider>();
		boxes->AddShape( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ) );
		boxes->AddShape( new_unique<BoxCollider>( Vec3( 0.5f, 1.0f, 0.5f ) ) );
		return boxes;
	}

	// Note: Each on its own body
	PhysicsActor& AddTwoBoxes()
	{
		PhysicsActor& actor = *m_World.CreateActor();
		actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
		return actor;
	}

	PhysicsWorld m_World;
};

TEST_F( PhysicsActorTests, StartsWithABodyAndNothingElse )
{
	PhysicsActor& actor = *m_World.CreateActor();
	ASSERT_EQ( m_World.GetActors().size(), 1u );
	EXPECT_EQ( m_World.GetActors()[0].get(), &actor );
	EXPECT_EQ( actor.GetBodyCount(), 1u );
	EXPECT_FALSE( actor.HasCollider() );
	EXPECT_EQ( actor.GetShapeCount(), 0u );
	EXPECT_EQ( actor.GetJointCount(), 0u );
	EXPECT_EQ( actor.GetBodyType(), BodyType::Dynamic );
	EXPECT_EQ( actor.GetBodyPose( 0 ), RigidTransform() );
	Step();
}

TEST_F( PhysicsActorTests, DestroyingItLeavesNothingOfIt )
{
	PhysicsActor& floor = AddBox( Vec3::V_Zero, BodyType::Static );
	PhysicsActor& box   = AddBox( Vec3( 0.0f, 0.99f, 0.0f ) );
	box.AddJoint( MakeJointAt<BallJoint>( nullptr, &box, MakePlace( Vec3( 0.0f, 3.0f, 0.0f ) ) ) );
	Step();
	EXPECT_EQ( m_World.GetPairs().size(), 1u );
	EXPECT_EQ( m_World.GetContacts().size(), 1u );
	EXPECT_EQ( m_World.GetIslands().size(), 1u );
	EXPECT_EQ( m_World.GetJoints().size(), 1u );

	m_World.DestroyActor( &box );
	ASSERT_EQ( m_World.GetActors().size(), 1u );
	EXPECT_EQ( m_World.GetActors()[0].get(), &floor );
	ASSERT_EQ( m_World.GetBodies().size(), 1u );
	EXPECT_EQ( m_World.GetBodies()[0], &floor.GetBody() );
	EXPECT_TRUE( m_World.GetPairs().empty() );
	EXPECT_TRUE( m_World.GetContacts().empty() );
	EXPECT_TRUE( m_World.GetIslands().empty() );
	EXPECT_TRUE( m_World.GetJoints().empty() );
}

TEST_F( PhysicsActorTests, DestroyingItTakesTheJointsOfOthersToIt )
{
	PhysicsActor& first  = AddBox( Vec3::V_Zero );
	PhysicsActor& second = AddBox( Vec3( 3.0f, 0.0f, 0.0f ) );
	second.AddJoint( MakeJointAt<BallJoint>( &first, &second, MakePlace( Vec3( 1.5f, 0.0f, 0.0f ) ) ) );
	Joint& toWorld = second.AddJoint( MakeJointAt<BallJoint>( nullptr, &second, MakePlace( Vec3( 3.0f, 2.0f, 0.0f ) ) ) );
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
	first.AddJoint( MakeJointAt<BallJoint>( nullptr, &second, RigidTransform() ) );
}

TEST_F( PhysicsActorTests, HasTheBodiesOfItsShapesAndTheFirstIsAlwaysTheSame )
{
	PhysicsActor&    actor = AddBox( Vec3( 1.0f, 2.0f, 3.0f ) );
	const RigidBody* first = &actor.GetBody();
	actor.SetVelocity( Vec3( 1.0f, 0.0f, 0.0f ), Vec3::V_Zero );

	actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
	ASSERT_EQ( actor.GetBodyCount(), 2u );
	EXPECT_EQ( &actor.GetBody(), first );
	EXPECT_EQ( actor.GetShapeCount(), 2u );
	for( u32 i = 0; i < 2; ++i )
	{
		EXPECT_EQ( &actor.GetBodyOfShape( i ), &actor.GetBody( i ) );
		EXPECT_EQ( actor.GetBody( i ).GetActor(), &actor );
		EXPECT_EQ( actor.GetBody( i ).GetIndex(), i );
		EXPECT_EQ( actor.GetBodyLinearVelocity( i ), Vec3( 1.0f, 0.0f, 0.0f ) );
		EXPECT_TRUE( IsClose( actor.GetBodyPose( i ).position, Vec3( 1.0f, 2.0f, 3.0f ), 1e-6f ) );
	}

	actor.SetCollider( new_unique<SphereCollider>( 0.5f ) );
	EXPECT_EQ( actor.GetBodyCount(), 1u );
	EXPECT_EQ( &actor.GetBody(), first );
	EXPECT_EQ( actor.GetShapeCount(), 1u );
	Step();
}

TEST_F( PhysicsActorTests, ItsMassIsSharedByVolume )
{
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetMass( 6.0f );
	EXPECT_FLOAT_EQ( actor.GetBody().GetMass(), 6.0f );
	actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
	EXPECT_FLOAT_EQ( actor.GetBody( 0 ).GetMass(), 2.0f );
	EXPECT_FLOAT_EQ( actor.GetBody( 1 ).GetMass(), 4.0f );

	unique<CompoundCollider> same = new_unique<CompoundCollider>();
	same->AddShape( new_unique<BoxCollider>( Vec3( 0.5f, 1.0f, 0.5f ) ) );
	same->AddShape( new_unique<BoxCollider>( Vec3( 0.5f, 1.0f, 0.5f ) ) );
	actor.SetCollider( std::move( same ), { 0, 1 } );
	EXPECT_FLOAT_EQ( actor.GetBody( 0 ).GetMass(), 3.0f );
	EXPECT_FLOAT_EQ( actor.GetBody( 1 ).GetMass(), 3.0f );
}

TEST_F( PhysicsActorTests, ThoseThatOverlapIgnoreEachOtherUntilTheyAreMadeAgain )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
	Step();
	EXPECT_EQ( m_World.GetContacts().size(), 1u );

	actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
	actor.IgnoreOverlaps();
	Step();
	EXPECT_TRUE( m_World.GetContacts().empty() );

	actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
	Step();
	EXPECT_EQ( m_World.GetContacts().size(), 1u );
}

TEST_F( PhysicsActorTests, PlacingItTakesAllItsBodiesAsTheyAre )
{
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
	actor.SetBodyPose( 1, MakePlace( Vec3( 2.0f, 0.0f, 0.0f ) ) );

	const RigidTransform pose( Vec3( 0.0f, 5.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );
	const Vec3           expected = TransformPoint( pose, Vec3( 2.0f, 0.0f, 0.0f ) );
	actor.SetInterpolatedPose( pose );
	EXPECT_TRUE( IsClose( actor.GetBodyPose( 0 ).position, pose.position, 1e-6f ) );
	EXPECT_TRUE( IsClose( actor.GetBodyPose( 1 ).position, expected, 1e-5f ) );

	// Note: Right away, without a step
	QueryHit hit;
	ASSERT_TRUE( m_World.Raycast( Ray( expected + Vec3( 0.0f, 0.0f, 5.0f ), Vec3( 0.0f, 0.0f, -1.0f ) ), 10.0f, hit ) );
	ASSERT_EQ( hit.actor, &actor );
	EXPECT_EQ( hit.shape, 1u );
	EXPECT_EQ( &hit.actor->GetBodyOfShape( hit.shape ), &actor.GetBody( 1 ) );
}

TEST_F( PhysicsActorTests, AStaticOneMovedByItsActorIsFoundAtOnce )
{
	PhysicsActor& wall = AddBox( Vec3::V_Zero, BodyType::Static );
	Step();
	wall.SetInterpolatedPose( MakePlace( Vec3( 10.0f, 0.0f, 0.0f ) ) );

	QueryHit hit;
	EXPECT_FALSE( m_World.Raycast( Ray( Vec3( 0.0f, 5.0f, 0.0f ), Vec3::V_Down ), 10.0f, hit ) );
	ASSERT_TRUE( m_World.Raycast( Ray( Vec3( 10.0f, 5.0f, 0.0f ), Vec3::V_Down ), 10.0f, hit ) );
	EXPECT_EQ( hit.actor, &wall );
}

TEST_F( PhysicsActorTests, OneThatTurnsStaticStopsWhereItIs )
{
	PhysicsActor& box = AddBox( Vec3::V_Zero );
	box.SetVelocity( Vec3( 5.0f, 0.0f, 0.0f ), Vec3::V_Zero );
	Step( 10 );
	const RigidTransform pose = box.GetBodyPose( 0 );
	EXPECT_NE( box.GetInterpolatedBodyPose( 0 ), pose );

	box.SetBodyType( BodyType::Static );
	Step();
	EXPECT_EQ( box.GetBodyPose( 0 ), pose );
	EXPECT_EQ( box.GetInterpolatedBodyPose( 0 ), pose );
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
	EXPECT_TRUE( IsClose( bodyPose.position, actor.GetInterpolatedBodyPose( 0 ).position, 1e-5f ) );
	EXPECT_NEAR( fabsf( bodyPose.rotation.Dot( actor.GetInterpolatedBodyPose( 0 ).rotation ) ), 1.0f, 1e-5f );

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
	AddBox( Vec3( 1.3f, 0.0f, 0.0f ), BodyType::Static ).SetCollisionFlags( flags );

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
	actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
	actor.IgnoreOverlaps();
	actor.SetBones( { ColliderBody::kNoBone, ColliderBody::kNoBone }, Vec3::V_One );
	EXPECT_FALSE( actor.MovesBones() );
	actor.SetBones( { ColliderBody::kNoBone, 1 }, Vec3::V_One );
	EXPECT_TRUE( actor.MovesBones() );
	actor.SetSkeleton( std::move( skeleton ) );

	// Note: Only the bone of the second body, and the one under it
	actor.SetBodyLinearVelocity( 1, Vec3::V_Right );
	Step( 60 );
	const Vec3 moved = actor.GetInterpolatedBodyPose( 1 ).position;
	EXPECT_GT( moved.x, 0.2f );
	EXPECT_TRUE( IsClose( TransformPoint( bones.GetObjectMatrix( 0 ), Vec3::V_Zero ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( bones.GetObjectMatrix( 1 ), Vec3::V_Zero ), moved + Vec3( 0.0f, 2.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( bones.GetObjectMatrix( 2 ), Vec3::V_Zero ), moved + Vec3( 0.0f, 3.0f, 0.0f ), 1e-5f ) );
}

TEST_F( PhysicsActorTests, StartsAtItsInitialVelocityAsOneSolid )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
	actor.IgnoreOverlaps();
	actor.SetBodyPose( 1, MakePlace( Vec3( 3.0f, 0.0f, 0.0f ) ) );
	actor.SetInitialVelocity( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ) );
	actor.SetBodyType( BodyType::Static );
	Step();
	EXPECT_EQ( actor.GetBodyLinearVelocity( 0 ), Vec3::V_Zero );

	// Note: The second has twice the mass, so they turn around a point 2 m from the first
	actor.SetBodyType( BodyType::Dynamic );
	Step();
	EXPECT_TRUE( IsClose( actor.GetBodyLinearVelocity( 0 ), Vec3( 1.0f, -2.0f, 0.0f ), 1e-4f ) );
	EXPECT_TRUE( IsClose( actor.GetBodyLinearVelocity( 1 ), Vec3( 1.0f, 1.0f, 0.0f ), 1e-4f ) );

	// Note: Only once
	actor.SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
	Step();
	EXPECT_EQ( actor.GetBodyLinearVelocity( 0 ), Vec3::V_Zero );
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

// Note: A collider doesn't know that there are bodies, nor where it is
TEST( PhysicsFolderTests, NoColliderIncludesTheBodies )
{
	int fileCount = 0;
	for( const std::filesystem::directory_entry& entry : std::filesystem::directory_iterator( GAIA3_ASSETS_PATH "../src/physics/collider" ) )
	{
		++fileCount;
		std::ifstream file( entry.path() );
		std::string   line;
		while( std::getline( file, line ) )
		{
			for( const char* header : { "rigidBody.h", "physicsActor.h", "physicsWorld.h" } )
			{
				EXPECT_EQ( line.find( header ), std::string::npos ) << entry.path() << ": " << line;
			}
		}
	}
	EXPECT_GT( fileCount, 10 );
}

TEST_F( PhysicsActorTests, ItsEntityIsToldOnceHoweverManyBodiesTouch )
{
	m_World.SetGravity( Vec3::V_Zero );
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	unique<CompoundCollider> boxes = MakeTwoBoxes();
	boxes->SetCollisionFlags( flags );

	// Note: Its own two also touch each other, which isn't told
	CollisionEntity entity;
	CollisionEntity ballEntity;
	PhysicsActor&   actor = *m_World.CreateActor();
	actor.SetCollider( std::move( boxes ), { 0, 1 } );
	actor.SetEntity( &entity );
	PhysicsActor& ball = AddActor( m_World, new_unique<SphereCollider>( 0.2f ), MakePlace( Vec3( 0.0f, 0.4f, 0.0f ) ) );
	ball.SetEntity( &ballEntity );
	Step();
	EXPECT_EQ( m_World.GetDetectedPairs().size(), 1u );
	ASSERT_EQ( entity.collisions.size(), 1u );
	EXPECT_TRUE( entity.collisions[0].bStarted );
	EXPECT_EQ( entity.collisions[0].other, &ball );
	ASSERT_EQ( ballEntity.collisions.size(), 1u );
	EXPECT_EQ( ballEntity.collisions[0].other, &actor );

	// Note: Another shape, that still touches it, is the same collision
	ball.SetCollider( new_unique<BoxCollider>( Vec3( 0.1f, 0.1f, 0.1f ) ) );
	Step();
	EXPECT_EQ( entity.collisions.size(), 1u );
	EXPECT_EQ( ballEntity.collisions.size(), 1u );

	m_World.DestroyActor( &actor );
	EXPECT_EQ( entity.collisions.size(), 1u );
	ASSERT_EQ( ballEntity.collisions.size(), 2u );
	EXPECT_FALSE( ballEntity.collisions[1].bStarted );
}

TEST_F( PhysicsActorTests, WithoutItsColliderItTouchesNothing )
{
	CollisionEntity entity;
	PhysicsActor&   floor = AddBox( Vec3::V_Zero, BodyType::Static );
	CollisionFlags  flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	floor.SetCollisionFlags( flags );
	floor.SetEntity( &entity );
	PhysicsActor& box = AddBox( Vec3( 0.0f, 0.9f, 0.0f ) );
	Step();
	ASSERT_EQ( entity.collisions.size(), 1u );

	box.SetCollider( nullptr );
	EXPECT_FALSE( box.HasCollider() );
	ASSERT_EQ( entity.collisions.size(), 2u );
	EXPECT_FALSE( entity.collisions[1].bStarted );
	QueryHit hit;
	ASSERT_TRUE( m_World.Raycast( Ray( Vec3( 0.0f, 5.0f, 0.0f ), Vec3::V_Down ), 10.0f, hit, { .bDetectors = true } ) );
	EXPECT_EQ( hit.actor, &floor );
	Step( 5 );
	EXPECT_EQ( entity.collisions.size(), 2u );
}

TEST_F( PhysicsActorTests, ItsBodiesPushEachOtherOnlyWhenItSelfCollides )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& actor = AddTwoBoxes();
	EXPECT_TRUE( actor.SelfCollides() );
	actor.SetSelfCollides( false );
	Step( 60 );
	EXPECT_TRUE( m_World.GetContacts().empty() );
	EXPECT_TRUE( IsClose( actor.GetBodyCentroid( 1 ), Vec3::V_Zero, 1e-6f ) );
	EXPECT_TRUE( actor.IsAsleep() );

	actor.SetSelfCollides( true );
	EXPECT_FALSE( actor.IsAsleep() );
	Step();
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	EXPECT_EQ( m_World.GetContacts()[0].first, &actor.GetBody( 0 ) );
	EXPECT_EQ( m_World.GetContacts()[0].second, &actor.GetBody( 1 ) );
	EXPECT_TRUE( m_World.GetPairs().empty() );
	Step( 60 );
	EXPECT_GT( actor.GetBodyCentroid( 0 ).Distance( actor.GetBodyCentroid( 1 ) ), 0.9f );

	// Note: Those of a joint never do
	actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
	actor.AddJoint( new_unique<BallJoint>( &actor, 0, &actor, 1, RigidTransform() ) );
	Step();
	EXPECT_TRUE( m_World.GetContacts().empty() );
}

// Note: Without a joint between them
TEST_F( PhysicsActorTests, LooseBodiesSleepAndWakeTogether )
{
	AddBox( Vec3( 0.0f, -0.5f, 0.0f ), BodyType::Static );
	for( const BodyType type : { BodyType::Dynamic, BodyType::Kinematic } )
	{
		m_World.SetGravity( Vec3::V_Zero );
		PhysicsActor& actor = AddTwoBoxes();
		actor.SetBodyType( type );
		actor.SetInterpolatedPose( MakePlace( Vec3( 0.0f, 10.0f, 0.0f ) ) );
		actor.SetBodyPose( 1, MakePlace( Vec3( 5.0f, 10.0f, 0.0f ) ) );
		actor.SetBodyLinearVelocity( 1, Vec3( 1.0f, 0.0f, 0.0f ) );
		Step( 120 );
		EXPECT_FALSE( actor.GetBody( 0 ).IsAsleep() );

		actor.SetBodyLinearVelocity( 1, Vec3::V_Zero );
		Step( 60 );
		EXPECT_TRUE( actor.GetBody( 0 ).IsAsleep() );
		EXPECT_TRUE( actor.GetBody( 1 ).IsAsleep() );

		actor.SetBodyLinearVelocity( 1, Vec3( 1.0f, 0.0f, 0.0f ) );
		EXPECT_FALSE( actor.GetBody( 0 ).IsAsleep() );
		m_World.DestroyActor( &actor );
	}
}

// Note: Otherwise a slow one would touch what isn't in its way
TEST_F( PhysicsActorTests, AFastBodyGivesNoReachToASlowOne )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& actor = AddTwoBoxes();
	actor.SetBodyPose( 1, MakePlace( Vec3( 0.0f, 10.0f, 0.0f ) ) );
	actor.SetBodyLinearVelocity( 1, Vec3( 0.0f, 60.0f, 0.0f ) );
	AddBox( Vec3( 1.2f, 0.0f, 0.0f ), BodyType::Static );
	PhysicsActor& ahead = AddBox( Vec3( 0.0f, 12.2f, 0.0f ), BodyType::Static );
	Step();
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	EXPECT_EQ( m_World.GetContacts()[0].first, &actor.GetBody( 1 ) );
	EXPECT_EQ( m_World.GetContacts()[0].second, &ahead.GetBody() );
}

TEST_F( PhysicsActorTests, LosingABodyThatTouchesTakesItsContacts )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& actor = AddTwoBoxes();
	actor.SetBodyPose( 1, MakePlace( Vec3( 0.0f, 10.0f, 0.0f ) ) );
	AddBox( Vec3( 0.9f, 0.0f, 0.0f ) );
	AddBox( Vec3( 0.9f, 10.0f, 0.0f ) );
	Step();
	EXPECT_EQ( m_World.GetContacts().size(), 2u );

	actor.SetCollider( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ) );
	EXPECT_TRUE( m_World.GetContacts().empty() );
	Step();
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	EXPECT_EQ( m_World.GetContacts()[0].first, &actor.GetBody() );
}

// Note: To the last bit
TEST_F( PhysicsActorTests, WithOneBodyTheWholeIsThatBody )
{
	const Vec3                  far( 100.0f, 0.0f, 0.0f );
	const Vec3                  up( 0.3f, 1.0f, 0.2f );
	std::vector<RigidTransform> poses[2];
	for( const bool bWhole : { false, true } )
	{
		PhysicsWorld  world;
		PhysicsActor& actor = AddActor( world, new_unique<BoxCollider>( Vec3( 0.5f, 0.2f, 0.3f ) ), RigidTransform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ) ), BodyType::Dynamic, 3.0f );
		actor.SetLocalPose( RigidTransform( Vec3( 0.1f, 0.2f, 0.3f ), GetQuatFromEuler( Vec3( 40.0f, 0.0f, 10.0f ) ) ) );
		const Vec3 point = actor.GetBodyCentroid( 0 ) + up;
		EXPECT_EQ( actor.GetCentroid(), actor.GetBodyCentroid( 0 ) );
		for( int i = 0; i < 30; ++i )
		{
			if( bWhole )
			{
				actor.AddForce( Vec3( 1.0f, 2.0f, 3.0f ) );
				actor.AddForceAt( Vec3( 0.0f, 2.0f, 0.0f ), point );
				actor.AddTorque( Vec3( 0.5f, 0.0f, 0.1f ) );
				actor.ApplyImpulse( Vec3( 0.1f, 0.0f, 0.0f ) );
				actor.ApplyImpulseAt( Vec3( 0.0f, 0.1f, 0.0f ), point );
			}
			else
			{
				actor.AddBodyForce( 0, Vec3( 1.0f, 2.0f, 3.0f ) );
				actor.AddBodyForceAt( 0, Vec3( 0.0f, 2.0f, 0.0f ), point );
				actor.AddBodyTorque( 0, Vec3( 0.5f, 0.0f, 0.1f ) );
				actor.ApplyBodyImpulse( 0, Vec3( 0.1f, 0.0f, 0.0f ) );
				actor.ApplyBodyImpulseAt( 0, Vec3( 0.0f, 0.1f, 0.0f ), point );
			}
			world.Update( world.GetStepTime() );
			poses[bWhole ? 1 : 0].push_back( actor.GetPose() );
		}
		EXPECT_EQ( actor.GetLinearVelocity(), actor.GetBodyLinearVelocity( 0 ) );
		EXPECT_EQ( actor.GetAngularVelocity(), actor.GetBodyAngularVelocity( 0 ) );
		EXPECT_EQ( actor.GetVelocityAt( far ), actor.GetBodyVelocityAt( 0, far ) );
	}
	EXPECT_EQ( poses[0], poses[1] );
}

TEST_F( PhysicsActorTests, SettingItsSpeedLeavesAWheelSpinning )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& car = AddTwoBoxes();
	car.SetBodyPose( 1, MakePlace( Vec3( 2.0f, -1.0f, 0.0f ) ) );
	const Vec3 spin( 30.0f, 0.0f, 0.0f );
	car.SetBodyAngularVelocity( 1, spin );
	EXPECT_EQ( car.GetAngularVelocity(), Vec3::V_Zero );

	const Vec3 linear( 1.0f, 2.0f, 3.0f );
	const Vec3 angular( 0.0f, 0.5f, 0.0f );
	car.SetLinearVelocity( linear );
	EXPECT_TRUE( IsClose( car.GetLinearVelocity(), linear, 1e-5f ) );
	EXPECT_TRUE( IsClose( car.GetBodyLinearVelocity( 0 ), car.GetBodyLinearVelocity( 1 ), 1e-5f ) );
	EXPECT_TRUE( IsClose( car.GetBodyAngularVelocity( 1 ), spin, 1e-5f ) );

	car.SetAngularVelocity( angular );
	EXPECT_TRUE( IsClose( car.GetLinearVelocity(), linear, 1e-5f ) );
	EXPECT_TRUE( IsClose( car.GetAngularVelocity(), angular, 1e-5f ) );
	EXPECT_TRUE( IsClose( car.GetBodyAngularVelocity( 1 ), spin + angular, 1e-5f ) );
	EXPECT_TRUE( IsClose( car.GetBodyLinearVelocity( 1 ), car.GetVelocityAt( car.GetBodyCentroid( 1 ) ), 1e-5f ) );
}

TEST_F( PhysicsActorTests, AnImpulseMovesNeitherALockedAxisNorOneThatIsNotDynamic )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& actor = AddTwoBoxes();
	actor.SetBodyPose( 1, MakePlace( Vec3( 2.0f, 0.0f, 1.0f ) ) );
	actor.SetLockedRotation( true, false, true );
	const Vec3 point = actor.GetCentroid() + Vec3( 1.0f, 2.0f, 3.0f );
	actor.ApplyImpulseAt( Vec3( 1.0f, 2.0f, 0.5f ), point );
	EXPECT_EQ( actor.GetAngularVelocity().x, 0.0f );
	EXPECT_EQ( actor.GetAngularVelocity().z, 0.0f );
	EXPECT_NE( actor.GetAngularVelocity().y, 0.0f );
	EXPECT_TRUE( IsClose( actor.GetLinearVelocity(), Vec3( 1.0f, 2.0f, 0.5f ), 1e-5f ) );
	const float turning = actor.GetAngularVelocity().y;
	actor.SetAngularVelocity( Vec3( 5.0f, turning, 5.0f ) );
	EXPECT_TRUE( IsClose( actor.GetAngularVelocity(), Vec3( 0.0f, turning, 0.0f ), 1e-5f ) );

	actor.SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
	for( const BodyType type : { BodyType::Static, BodyType::Kinematic } )
	{
		actor.SetBodyType( type );
		const RigidTransform pose = actor.GetPose();
		actor.ApplyImpulse( Vec3::V_Up );
		actor.ApplyImpulseAt( Vec3::V_Up, point );
		actor.AddForceAt( Vec3::V_Up, point );
		actor.AddTorque( Vec3::V_Up );
		EXPECT_EQ( actor.GetLinearVelocity(), Vec3::V_Zero );
		Step( 5 );
		EXPECT_EQ( actor.GetPose(), pose );
	}
}

// Note: The second of an actor, and the same one as the only body of another
TEST_F( PhysicsActorTests, ABodyDoesTheSameAsIfItWereAlone )
{
	const RigidTransform place( Vec3( 5.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ) );
	PhysicsWorld         otherWorld;
	PhysicsActor&        two   = AddTwoBoxes();
	PhysicsActor&        alone = AddActor( otherWorld, new_unique<BoxCollider>( Vec3( 0.5f, 1.0f, 0.5f ) ), place, BodyType::Dynamic, two.GetBody( 1 ).GetMass() );
	two.SetInterpolatedPose( RigidTransform( Vec3( -4.0f, 0.0f, 2.0f ), GetQuatFromEuler( Vec3( 0.0f, 70.0f, 0.0f ) ) ) );
	const RigidTransform first = two.GetBodyPose( 0 );
	two.SetBodyPose( 1, place );
	EXPECT_EQ( two.GetBodyPose( 0 ), first );
	EXPECT_TRUE( IsClose( two.GetBodyPose( 1 ).position, place.position, 1e-5f ) );
	EXPECT_TRUE( IsClose( two.GetInterpolatedBodyPose( 1 ).position, place.position, 1e-5f ) );

	const Vec3 point = place.position + Vec3( 0.2f, 0.5f, -0.3f );
	for( const auto& [actor, body] : { std::pair<PhysicsActor*, u32>( &two, 1 ), std::pair<PhysicsActor*, u32>( &alone, 0 ) } )
	{
		actor->SetBodyLinearVelocity( body, Vec3( 1.0f, 2.0f, 0.0f ) );
		actor->SetBodyAngularVelocity( body, Vec3( 0.0f, 1.0f, 2.0f ) );
		actor->ApplyBodyImpulse( body, Vec3( 0.1f, 0.0f, 0.2f ) );
		actor->ApplyBodyImpulseAt( body, Vec3( 0.1f, 0.3f, 0.2f ), point );
		actor->AddBodyForce( body, Vec3( 1.0f, 0.0f, 0.0f ) );
		actor->AddBodyForceAt( body, Vec3( 0.0f, 0.0f, 2.0f ), point );
		actor->AddBodyTorque( body, Vec3( 0.0f, 1.0f, 0.0f ) );
	}
	EXPECT_TRUE( IsClose( two.GetBodyVelocityAt( 1, point ), alone.GetBodyVelocityAt( 0, point ), 1e-4f ) );
	EXPECT_EQ( two.GetBodyLinearVelocity( 0 ), Vec3::V_Zero );
	for( int i = 0; i < 30; ++i )
	{
		Step();
		otherWorld.Update( otherWorld.GetStepTime() );
	}
	EXPECT_TRUE( IsClose( two.GetBodyCentroid( 1 ), alone.GetCentroid(), 1e-3f ) );
	EXPECT_TRUE( IsClose( two.GetBodyLinearVelocity( 1 ), alone.GetLinearVelocity(), 1e-3f ) );
	EXPECT_TRUE( IsClose( two.GetBodyAngularVelocity( 1 ), alone.GetAngularVelocity(), 1e-3f ) );
	EXPECT_NEAR( fabsf( two.GetBodyPose( 1 ).rotation.Dot( alone.GetPose().rotation ) ), 1.0f, 1e-5f );
}

// Note: The same goes for making and destroying one
TEST_F( PhysicsActorTests, ChangingAColliderInTheMiddleOfUpdateAsserts )
{
	class ChangingEntity : public TestPhysicsEntity
	{
	public:
		void SetPoseFromPhysics( const RigidTransform& pose ) override
		{
			actor->SetCollider( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ) );
			actor->SetEntity( nullptr );
		}

		PhysicsActor* actor = nullptr;
	};

	ChangingEntity entity;
	PhysicsActor&  box = AddBox( Vec3::V_Zero );
	entity.actor       = &box;
	box.SetEntity( &entity );
	{
		ExpectAsserts expected( 1 );
		Step( 3 );
	}

	// Note: And right after it, not
	box.SetCollider( new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ) );
	m_World.DestroyActor( m_World.CreateActor() );
}

// Note: Which changes the pairs that are being told
TEST_F( PhysicsActorTests, OneToldOfAnEndCanLoseItsColliderToo )
{
	class LeavingEntity : public TestPhysicsEntity
	{
	public:
		void OnCollisionEnded( PhysicsActor& other ) override
		{
			++endedCount;
			if( leaving != nullptr )
			{
				leaving->SetCollider( nullptr );
			}
		}

		PhysicsActor* leaving    = nullptr;
		int           endedCount = 0;
	};

	m_World.SetGravity( Vec3::V_Zero );
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );

	LeavingEntity              entities[3];
	std::vector<PhysicsActor*> actors;
	for( LeavingEntity& entity : entities )
	{
		PhysicsActor& actor = AddBox( Vec3::V_Zero );
		actor.SetCollisionFlags( flags );
		actor.SetEntity( &entity );
		actors.push_back( &actor );
	}
	entities[1].leaving = actors[1];
	Step();

	actors[0]->SetCollider( nullptr );
	EXPECT_EQ( entities[1].endedCount, 1 );
	EXPECT_EQ( entities[2].endedCount, 2 );
	for( PhysicsActor* actor : actors )
	{
		actor->SetEntity( nullptr );
	}
}

TEST_F( PhysicsActorTests, AnotherColliderLeavesNoContactsOfTheOldOne )
{
	AddBox( Vec3( 0.0f, -1.0f, 0.0f ), BodyType::Static );
	PhysicsActor& box = AddBox( Vec3( 0.0f, -0.01f, 0.0f ) );
	Step();
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	box.SetCollider( new_unique<SphereCollider>( 0.5f ) );
	EXPECT_TRUE( m_World.GetContacts().empty() );
	Step();
	EXPECT_EQ( m_World.GetContacts().size(), 1u );
}

TEST_F( PhysicsActorTests, SettingsReachEveryBody )
{
	PhysicsActor& actor = *m_World.CreateActor();
	actor.SetCollider( MakeTwoBoxes(), { 0, 1 } );
	actor.SetBodyType( BodyType::Kinematic );
	actor.SetLockedRotation( true, true, true );
	for( u32 i = 0; i < 2; ++i )
	{
		EXPECT_EQ( actor.GetBody( i ).GetType(), BodyType::Kinematic );
		EXPECT_TRUE( actor.GetBody( i ).HasLockedRotation() );
	}
}
} // namespace
