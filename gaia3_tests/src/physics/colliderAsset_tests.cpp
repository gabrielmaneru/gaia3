#include "testHelpers.h"

#include <app/app.h>
#include <app/components/physicsComponent.h>
#include <app/scene/level.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/topology/box.h>
#include <core/physics/collider/compoundCollider.h>
#include <core/physics/collider/hullCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/colliderAsset.h>
#include <core/physics/shapes/collisionHull.h>

#include <math.h>
#include <vector>

namespace
{
ConvexHull MakeBox( const Vec3& min, const Vec3& max )
{
	std::vector<Vec3> points( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( min, max, points.data() );
	return ConvexHull( points );
}

std::vector<ColliderShape> MakeShapes()
{
	ColliderShape first;
	first.hull                       = MakeBox( Vec3( -0.1f, 0.2f, -0.3f ), Vec3( 1.0f / 3.0f, 2.0f, 0.7f ) );
	first.Editor_settings.maxCorners = 17;
	first.Editor_settings.fit        = 0.3f;
	first.Editor_settings.pinned     = { Vec3( 0.1f, 0.2f, 0.3f ) };
	first.Editor_settings.cuts       = { ColliderCut{ 3, 0.15f }, ColliderCut{ 0, 0.4f } };
	first.Editor_settings.planes     = { Plane( Vec3( 1.0f, 2.0f, 3.0f ), 4.0f ), Plane( -Vec3::V_Up, 0.5f ) };
	first.Editor_settings.meshes     = { "Body", "Left \"ear\"" };

	ColliderShape second;
	second.hull    = ConvexHull( { Vec3::V_Zero, Vec3::V_Right, Vec3::V_Up, Vec3::V_Back } );
	second.density = 2.5f;
	second.flags   = CollisionFlags{ 4, 8, 3 };
	return { first, second };
}

// Note: All the shapes are in one body
ColliderData MakeData( const std::vector<ColliderShape>& shapes )
{
	ColliderData data;
	data.bodies.emplace_back().shapes = shapes;
	return data;
}

// Note: A door with a round handle on a wall, a ball that hangs from it, and a joint of each type
ColliderData MakeDoor()
{
	ColliderData  data;
	ColliderBody& wall = data.bodies.emplace_back();
	wall.shapes        = MakeShapes();
	wall.Editor_label  = "Wall";

	ColliderBody& door    = data.bodies.emplace_back();
	door.Editor_label     = "Door \"left\"";
	door.bone             = 3;
	door.Editor_boneLabel = "Hinge";
	for( const ColliderType type : { ColliderType::Box, ColliderType::Cylinder, ColliderType::Capsule } )
	{
		ColliderShape& shape = door.shapes.emplace_back();
		shape.type           = type;
		shape.pose           = RigidTransform( Vec3( 0.1f, 0.2f, 1.0f / 3.0f ), GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ) );
		shape.size           = Vec3( 0.9f, 2.1f, 0.05f );
		shape.radius         = 0.03f;
		shape.height         = 0.2f;
	}
	door.shapes[1].flags   = CollisionFlags{ 4, 8, 3 };
	door.shapes[1].density = 0.0f;

	ColliderShape ball;
	ball.type   = ColliderType::Sphere;
	ball.radius = 0.3f;
	data.bodies.emplace_back().shapes.push_back( ball );

	ColliderJoint hinge;
	hinge.type        = JointType::Hinge;
	hinge.place       = RigidTransform( Vec3( 1.0f, 2.0f, 0.1f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );
	hinge.lowest      = -0.1f;
	hinge.highest     = 2.0f;
	hinge.friction    = 0.7f;
	hinge.motorSpeed  = -1.5f;
	hinge.motorTorque = 20.0f;

	ColliderJoint spring;
	spring.type           = JointType::Spring;
	spring.first          = 2;
	spring.second         = 0;
	spring.end            = Vec3( 0.0f, 3.0f, 0.1f );
	spring.length         = 1.2f;
	spring.frequency      = 2.5f;
	spring.damping        = 0.6f;
	spring.shortest       = 0.5f;
	spring.bBodiesCollide = true;

	ColliderJoint shoulder;
	shoulder.first  = 1;
	shoulder.second = 2;
	shoulder.cone   = 0.8f;
	shoulder.middle = GetQuatFromEuler( Vec3( 45.0f, 0.0f, 10.0f ) );
	shoulder.lowest = -0.3f;
	data.joints     = { hinge, spring, shoulder };
	return data;
}

class CompoundComponentTests : public testing::Test
{
protected:
	void SetUp() override
	{
		ColliderShape shape;
		shape.hull = MakeBox( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 3.0f, 2.0f ) );
		ASSERT_TRUE( ColliderAsset::Editor_WriteFile( m_Directory.PathTo( "colliders/testBlock.collider" ), MakeData( { shape } ) ) );
		ASSERT_TRUE( ColliderAsset::Editor_WriteFile( m_Directory.PathTo( "colliders/testShapes.collider" ), MakeData( MakeShapes() ) ) );
		ASSERT_TRUE( App::GetSession().Init( "", "", m_Directory.GetPath() ) );
		m_Entity   = m_Level.CreateEntity( "Block" );
		m_Collider = m_Entity->AddComponent<PhysicsComponent>();
		m_Collider->Editor_SetCompound( "testBlock" );
		ASSERT_NE( GetHull(), nullptr );
	}
	void TearDown() override { App::GetSession().Shutdown(); }

	// Note: The hull of a shape, or null when it has none
	const CollisionHull* GetHull( u32 shape = 0 ) const
	{
		const Collider& compound = m_Collider->GetOwner()->GetActor()->GetCollider();
		return shape < compound.GetShapeCount() ? static_cast<const HullCollider&>( compound.GetShape( shape ) ).GetHull() : nullptr;
	}

	// Note: Every corner is where the entity puts the corner of the box
	void ExpectAtEntity() const
	{
		const Matrix44 toWorld = GetMatrix44FromScaledTransform( m_Entity->GetTransform() );
		for( u32 i = 0; i < BoxTopology::kVertexCount; ++i )
		{
			const Vec3 corner( i & 1 ? 2.0f : 1.0f, i & 2 ? 3.0f : 0.0f, i & 4 ? 2.0f : 0.0f );
			const Vec3 local = TransformPoint( Inverse( m_Collider->GetOwner()->GetActor()->GetPose() ), TransformPoint( toWorld, corner ) );

			float nearest = 1000.0f;
			for( const Vec3& other : GetHull()->GetHull().GetCorners() )
			{
				nearest = Min( nearest, local.Distance( other ) );
			}
			EXPECT_NEAR( nearest, 0.0f, 1e-3f );
		}
	}

	ScopedTempDir            m_Directory;
	Level                    m_Level;
	Entity*                  m_Entity = nullptr;
	shared<PhysicsComponent> m_Collider;
};
} // namespace

TEST( ColliderAssetTests, LoadsAsItWasSaved )
{
	const std::vector<ColliderShape> saved = MakeShapes();
	const ScopedTempDir              directory;
	ASSERT_TRUE( ColliderAsset::Editor_WriteFile( directory.PathTo( "colliders/testBoth.collider" ), MakeData( saved ) ) );

	ColliderAsset asset( directory.PathTo( "colliders/testBoth.collider" ) );
	ASSERT_TRUE( asset.Load() );
	ASSERT_EQ( asset.GetData().bodies.size(), 1u );
	const std::vector<ColliderShape>& loaded = asset.GetData().bodies[0].shapes;
	ASSERT_EQ( loaded.size(), 2u );
	for( u64 i = 0; i < loaded.size(); ++i )
	{
		EXPECT_TRUE( loaded[i].hull.GetCorners() == saved[i].hull.GetCorners() );
		ASSERT_EQ( loaded[i].hull.GetMesh().GetFaceCount(), saved[i].hull.GetMesh().GetFaceCount() );
		for( u32 face = 0; face < saved[i].hull.GetMesh().GetFaceCount(); ++face )
		{
			EXPECT_EQ( loaded[i].hull.GetMesh().GetFaceCorners( face ), saved[i].hull.GetMesh().GetFaceCorners( face ) );
		}
	}

	const ColliderSettings& settings = loaded[0].Editor_settings;
	EXPECT_EQ( settings.maxCorners, 17u );
	EXPECT_EQ( settings.fit, 0.3f );
	EXPECT_TRUE( settings.pinned == saved[0].Editor_settings.pinned );
	ASSERT_EQ( settings.cuts.size(), 2u );
	EXPECT_EQ( settings.cuts[1].side, 0u );
	EXPECT_EQ( settings.cuts[1].depth, 0.4f );
	EXPECT_EQ( settings.meshes, saved[0].Editor_settings.meshes );
	EXPECT_TRUE( settings.planes == saved[0].Editor_settings.planes );

	EXPECT_EQ( loaded[0].density, 1.0f );
	EXPECT_FALSE( loaded[0].flags.has_value() );
	EXPECT_EQ( loaded[1].density, 2.5f );
	ASSERT_TRUE( loaded[1].flags.has_value() );
	EXPECT_EQ( loaded[1].flags->types, 4u );
	EXPECT_EQ( loaded[1].flags->resolve, 8u );
	EXPECT_EQ( loaded[1].flags->detect, 3u );
}

TEST( ColliderAssetTests, WhatIsNotAColliderIsRefused )
{
	ColliderData data = MakeDoor();
	for( const char* text : { "", "[]", "{", "{\"version\": 1}", "{\"version\": 2, \"bodies\": []}", "{\"version\": 2, \"bodies\": [{\"shapes\": []}]}", "{\"version\": 2, \"bodies\": [{\"shapes\": [{\"type\": \"Cone\"}]}]}", "{\"version\": 2, \"bodies\": [{\"shapes\": [{\"type\": \"Sphere\", \"radius\": 0}]}]}", "{\"version\": 1, \"pieces\": []}", "{\"version\": 1, \"pieces\": [1]}", "{\"version\": 1, \"pieces\": [{\"corners\": [[0, 0, 0], [1, 0, 0], [0, 1, 0]], \"faces\": [[0, 1, 2]]}]}", "{\"version\": 1, \"pieces\": [{\"corners\": [[0, \"a\", 0]], \"faces\": [[0, -1]]}]}" } )
	{
		EXPECT_FALSE( ColliderAsset::ReadText( text, data ) ) << text;
	}
	EXPECT_EQ( data.bodies.size(), 3u );
	EXPECT_FALSE( ColliderAsset::ReadFile( "missing.collider", data ) );

	const std::string text = ColliderAsset::Editor_WriteText( data );
	for( const char* density : { "-1", "\"a\"" } )
	{
		std::string broken = text;
		broken.replace( broken.find( "\"density\" : 2.5" ), 15, std::string( "\"density\" : " ) + density );
		EXPECT_FALSE( ColliderAsset::ReadText( broken, data ) ) << density;
	}
	std::string broken = text;
	broken.replace( broken.find( "\"flags\" :" ), 9, "\"flags\" : 3, \"other\" :" );
	EXPECT_FALSE( ColliderAsset::ReadText( broken, data ) );

	broken = text;
	broken.replace( broken.find( "\"planes\" :" ), 10, "\"planes\" : [[0, 0, 0, 1]], \"other\" :" );
	EXPECT_FALSE( ColliderAsset::ReadText( broken, data ) );

	std::string newer = text;
	newer.replace( newer.find( "\"version\" : 2" ), 13, "\"version\" : 9" );
	EXPECT_FALSE( ColliderAsset::ReadText( newer, data ) );

	const ScopedTempDir directory;
	ColliderAsset       asset( directory.Write( "testBroken.collider", "{}" ) );
	LogCapture          log;
	EXPECT_FALSE( asset.Load() );
	EXPECT_TRUE( log.Contains( "error: ColliderAsset testBroken" ) );
}

TEST( ColliderAssetTests, BodiesAndJointsLoadAsTheyWereSaved )
{
	const ColliderData saved = MakeDoor();
	ColliderData       loaded;
	ASSERT_TRUE( ColliderAsset::ReadText( ColliderAsset::Editor_WriteText( saved ), loaded ) );

	ASSERT_EQ( loaded.bodies.size(), 3u );
	for( u64 i = 0; i < loaded.bodies.size(); ++i )
	{
		EXPECT_EQ( loaded.bodies[i].Editor_label, saved.bodies[i].Editor_label );
		EXPECT_EQ( loaded.bodies[i].bone, saved.bodies[i].bone );
		EXPECT_EQ( loaded.bodies[i].Editor_boneLabel, saved.bodies[i].Editor_boneLabel );
		ASSERT_EQ( loaded.bodies[i].shapes.size(), saved.bodies[i].shapes.size() );
		for( u64 j = 0; j < loaded.bodies[i].shapes.size(); ++j )
		{
			const ColliderShape& shape    = loaded.bodies[i].shapes[j];
			const ColliderShape& expected = saved.bodies[i].shapes[j];
			EXPECT_EQ( shape.type, expected.type );
			EXPECT_TRUE( shape.pose == expected.pose );
			EXPECT_TRUE( shape.size == expected.size );
			EXPECT_EQ( shape.radius, expected.radius );
			EXPECT_EQ( shape.height, expected.height );
			EXPECT_EQ( shape.density, expected.density );
			EXPECT_EQ( shape.flags.has_value(), expected.flags.has_value() );
			EXPECT_TRUE( shape.hull.GetCorners() == expected.hull.GetCorners() );
		}
	}

	ASSERT_EQ( loaded.joints.size(), 3u );
	for( u64 i = 0; i < loaded.joints.size(); ++i )
	{
		const ColliderJoint& joint    = loaded.joints[i];
		const ColliderJoint& expected = saved.joints[i];
		EXPECT_EQ( joint.type, expected.type );
		EXPECT_EQ( joint.first, expected.first );
		EXPECT_EQ( joint.second, expected.second );
		EXPECT_TRUE( joint.place == expected.place );
		EXPECT_EQ( joint.cone, expected.cone );
		EXPECT_EQ( joint.lowest, expected.lowest );
		EXPECT_EQ( joint.highest, expected.highest );
		EXPECT_TRUE( joint.middle == expected.middle );
		EXPECT_EQ( joint.friction, expected.friction );
		EXPECT_EQ( joint.bBodiesCollide, expected.bBodiesCollide );
		EXPECT_EQ( joint.motorSpeed, expected.motorSpeed );
		EXPECT_EQ( joint.motorTorque, expected.motorTorque );
		EXPECT_TRUE( joint.end == expected.end );
		EXPECT_EQ( joint.length, expected.length );
		EXPECT_EQ( joint.frequency, expected.frequency );
		EXPECT_EQ( joint.damping, expected.damping );
		EXPECT_EQ( joint.shortest, expected.shortest );
		EXPECT_EQ( joint.longest, expected.longest );
	}
}

TEST( ColliderAssetTests, AJointToNoBodyOrToItselfIsRefusedAndSaysWhy )
{
	ColliderData loaded;
	ColliderData data    = MakeDoor();
	data.joints[1].first = 3;
	{
		LogCapture log;
		EXPECT_FALSE( ColliderAsset::ReadText( ColliderAsset::Editor_WriteText( data ), loaded ) );
		EXPECT_TRUE( log.Contains( "joint 1 is between the bodies 3 and 0, and there are only 3" ) );
	}
	data.joints[1].first = 0;
	{
		LogCapture log;
		EXPECT_FALSE( ColliderAsset::ReadText( ColliderAsset::Editor_WriteText( data ), loaded ) );
		EXPECT_TRUE( log.Contains( "joint 1 is from body 0 to itself" ) );
	}
	data                  = MakeDoor();
	data.joints[0].lowest = 2.5f;
	{
		LogCapture log;
		EXPECT_FALSE( ColliderAsset::ReadText( ColliderAsset::Editor_WriteText( data ), loaded ) );
		EXPECT_TRUE( log.Contains( "joint 0 isn't valid" ) );
	}
	EXPECT_TRUE( loaded.IsEmpty() );
}

TEST( ColliderAssetTests, AFileFromBeforeIsOneBodyWithTheDefaultSettings )
{
	ColliderData data;
	ASSERT_TRUE( ColliderAsset::ReadText( "{\"version\": 1, \"pieces\": [{\"corners\": [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], "
	                                      "\"faces\": [[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]]}]}",
	                                      data ) );
	ASSERT_EQ( data.bodies.size(), 1u );
	const std::vector<ColliderShape>& shapes = data.bodies[0].shapes;
	ASSERT_EQ( shapes.size(), 1u );
	EXPECT_EQ( shapes[0].type, ColliderType::Hull );
	EXPECT_TRUE( data.joints.empty() );
	EXPECT_EQ( data.bodies[0].bone, ColliderBody::kNoBone );
	EXPECT_EQ( shapes[0].Editor_settings.maxCorners, ColliderSettings().maxCorners );
	EXPECT_EQ( shapes[0].Editor_settings.fit, ColliderSettings().fit );
	EXPECT_TRUE( shapes[0].Editor_settings.planes.empty() );
	EXPECT_EQ( shapes[0].density, 1.0f );
	EXPECT_FALSE( shapes[0].flags.has_value() );
}

TEST( CollisionHullTests, KeepsTheSpaceItCameIn )
{
	const Quat          turn   = GetQuatFromEuler( Vec3( 20.0f, 40.0f, 60.0f ) );
	const Matrix44      turned = MakeTranslation( Vec3( 3.0f, 4.0f, 5.0f ) ) * MakeRotation( turn );
	const ConvexHull    box    = MakeBox( Vec3( -1.0f, -2.0f, -3.0f ), Vec3( 1.0f, 2.0f, 3.0f ) ).Transformed( turned );
	const CollisionHull hull( box );
	EXPECT_TRUE( hull.GetHull().GetCorners() == box.GetCorners() );
	EXPECT_TRUE( IsClose( hull.GetMass().centroid, Vec3( 3.0f, 4.0f, 5.0f ), 1e-4f ) );

	const CollisionHull scaled( box, Vec3( 2.0f, 1.0f, -1.0f ) );
	EXPECT_TRUE( IsClose( scaled.GetMass().centroid, Vec3( 6.0f, 4.0f, -5.0f ), 1e-4f ) );
	EXPECT_NEAR( scaled.GetMass().volume, 96.0f, 1e-2f );
}

TEST_F( CompoundComponentTests, ItsCornersAreWhereTheEntityPutsThem )
{
	ExpectAtEntity();
	m_Entity->SetPosition( Vec3( 5.0f, 6.0f, 7.0f ) );
	m_Entity->SetRotation( GetQuatFromEuler( Vec3( 30.0f, 50.0f, 70.0f ) ) );
	ExpectAtEntity();
	m_Entity->SetScale( Vec3( 2.0f, 1.0f, -3.0f ) );
	ExpectAtEntity();
	EXPECT_NEAR( GetHull()->GetMass().volume, 36.0f, 1e-2f );
}

TEST_F( CompoundComponentTests, ABodyTurnsAroundItsCenterOfMass )
{
	m_Entity->SetScale( Vec3( 1.0f, 2.0f, 1.0f ) );
	m_Entity->SetRotation( GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	shared<PhysicsComponent> body = m_Collider;
	body->SetBodyType( BodyType::Dynamic );
	EXPECT_TRUE( IsClose( body->GetOwner()->GetActor()->GetCentroid(), Vec3( 1.0f, 3.0f, -1.5f ), 1e-4f ) );

	// Note: A box of 1 by 6 by 2, along the axes of its mass
	body->SetMass( 12.0f );
	const Vec3 inertia = body->GetOwner()->GetActor()->GetBody().GetInertia();
	EXPECT_NEAR( inertia.x + inertia.y + inertia.z, 2.0f * ( 1.0f + 36.0f + 4.0f ), 1e-2f );
	EXPECT_NEAR( Min( Min( inertia.x, inertia.y ), inertia.z ), 5.0f, 1e-2f );

	body->SetBodyType( BodyType::Kinematic );
	body->GetOwner()->GetActor()->SetAngularVelocity( Vec3( 1.0f, 2.0f, 3.0f ) );
	for( int i = 0; i < 30; ++i )
	{
		m_Level.Update( m_Level.GetPhysicsWorld().GetStepTime() );
	}
	EXPECT_TRUE( IsClose( body->GetOwner()->GetActor()->GetCentroid(), Vec3( 1.0f, 3.0f, -1.5f ), 1e-3f ) );

	// Note: The entity is drawn one step behind, and moves with the body around the center
	const Vec3 center = TransformPoint( GetMatrix44FromScaledTransform( m_Entity->GetTransform() ), Vec3( 1.5f, 1.5f, 1.0f ) );
	EXPECT_TRUE( IsClose( center, body->GetOwner()->GetActor()->GetCentroid(), 1e-3f ) );
	EXPECT_TRUE( IsClose( m_Entity->GetScale(), Vec3( 1.0f, 2.0f, 1.0f ), 1e-5f ) );
}

TEST_F( CompoundComponentTests, TheBodyStaysWhereTheEntityIsPut )
{
	m_Collider->SetBodyType( BodyType::Dynamic );
	const Quat turn = GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) );
	m_Entity->SetRotation( turn );
	m_Entity->SetPosition( Vec3( 0.0f, 10.0f, 0.0f ) );
	ExpectAtEntity();
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), Vec3( 0.0f, 10.0f, 0.0f ), 1e-5f ) );
	EXPECT_NEAR( fabsf( m_Entity->GetRotation().Dot( turn ) ), 1.0f, 1e-5f );
}

TEST_F( CompoundComponentTests, AMissingColliderOnlyLogsIt )
{
	LogCapture log;
	m_Collider->Editor_SetCompound( "missing" );
	EXPECT_EQ( GetHull(), nullptr );
	EXPECT_TRUE( log.Contains( "PhysicsComponent: failed to load missing" ) );

	m_Collider->SetBodyType( BodyType::Dynamic );
	EXPECT_GT( m_Collider->GetOwner()->GetActor()->GetBody().GetInertia().x, 0.0f );
}

TEST_F( CompoundComponentTests, EveryShapeOfItsFileIsThere )
{
	LogCapture log;
	m_Collider->Editor_SetCompound( "testShapes" );
	const std::vector<ColliderShape> shapes = MakeShapes();
	ASSERT_EQ( m_Collider->GetOwner()->GetActor()->GetCollider().GetShapeCount(), 2u );
	for( u32 i = 0; i < 2; ++i )
	{
		EXPECT_NEAR( GetHull( i )->GetMass().volume, shapes[i].hull.GetVolume(), 1e-3f );
	}
	EXPECT_FALSE( log.Contains( "error" ) );

	// Note: The center of mass depends on the density of each shape
	const float         firstMass  = shapes[0].hull.GetVolume();
	const float         secondMass = shapes[1].hull.GetVolume() * shapes[1].density;
	const Vec3          expected   = ( CollisionHull( shapes[0].hull ).GetMass().centroid * Scalar( firstMass ) + CollisionHull( shapes[1].hull ).GetMass().centroid * Scalar( secondMass ) ) * Scalar( 1.0f / ( firstMass + secondMass ) );
	const PhysicsActor& actor      = *m_Collider->GetOwner()->GetActor();
	EXPECT_TRUE( IsClose( TransformPoint( actor.GetPose(), actor.GetCollider().GetCentroid() ), expected, 1e-4f ) );

	// Note: Another .collider, which has a single shape
	m_Collider->Editor_SetCompound( "testBlock" );
	EXPECT_EQ( m_Collider->GetOwner()->GetActor()->GetCollider().GetShapeCount(), 1u );
}

TEST_F( CompoundComponentTests, AShapeWithoutFlagsTakesTheComponents )
{
	m_Collider->Editor_SetCompound( "testShapes" );
	const Collider& compound = m_Collider->GetOwner()->GetActor()->GetCollider();
	EXPECT_EQ( compound.GetShape( 0 ).GetCollisionFlags().types, 1u );
	EXPECT_EQ( compound.GetShape( 1 ).GetCollisionFlags().types, 4u );

	m_Collider->SetCollisionFlags( CollisionFlags{ 2, 16, 0 } );
	EXPECT_EQ( compound.GetShape( 0 ).GetCollisionFlags().types, 2u );
	EXPECT_EQ( compound.GetShape( 0 ).GetCollisionFlags().resolve, 16u );
	EXPECT_EQ( compound.GetShape( 1 ).GetCollisionFlags().types, 4u );
	EXPECT_EQ( compound.GetShape( 1 ).GetCollisionFlags().resolve, 8u );
	EXPECT_EQ( compound.GetCollisionFlags().types, 6u );

	// Note: Also after changing the scale, which makes another collider
	m_Entity->SetScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	const Collider& scaled = m_Collider->GetOwner()->GetActor()->GetCollider();
	EXPECT_EQ( scaled.GetShape( 0 ).GetCollisionFlags().types, 2u );
	EXPECT_EQ( scaled.GetShape( 1 ).GetCollisionFlags().types, 4u );
}

// Note: Levels save the number of the type
TEST_F( CompoundComponentTests, ALevelSavedWithAHullHasACompound )
{
	EXPECT_EQ( static_cast<int>( ColliderType::Compound ), 4 );
	EXPECT_EQ( static_cast<int>( ColliderType::Cylinder ), 5 );
}

TEST_F( CompoundComponentTests, FallsOnAFloorOfItsLevel )
{
	m_Entity->SetPosition( Vec3( 0.0f, 0.5f, 0.0f ) );
	m_Collider->SetBodyType( BodyType::Dynamic );

	// Note: The box is one unit in size before the scale
	Entity* floor = m_Level.CreateEntity( "Floor" );
	floor->AddComponent<PhysicsComponent>();
	floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );
	floor->SetScale( Vec3( 20.0f, 1.0f, 20.0f ) );

	PhysicsWorld& world = m_Level.GetPhysicsWorld();
	for( int i = 0; i < 180; ++i )
	{
		m_Level.Update( world.GetStepTime() );
	}
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), Vec3::V_Zero, 0.01f ) );
	ExpectAtEntity();

	// Note: The block goes from 1 to 2 along X, and up to 3
	QueryHit hit;
	ASSERT_TRUE( world.Raycast( Ray( Vec3( 1.5f, 10.0f, 1.0f ), Vec3::V_Down ), 20.0f, hit ) );
	EXPECT_EQ( hit.actor, m_Collider->GetOwner()->GetActor() );
	EXPECT_NEAR( hit.distance, 7.0f, 0.01f );

	const SphereCollider sphere( 0.5f );
	RigidTransform       ballPose( Vec3( 0.6f, 1.5f, 1.0f ), Quat::V_Identity );
	EXPECT_EQ( world.Overlap( sphere, ballPose ).size(), 1u );
	ballPose.position.x = 0.4f;
	EXPECT_TRUE( world.Overlap( sphere, ballPose ).empty() );
}
