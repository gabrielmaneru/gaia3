#include "testHelpers.h"

#include <components/rigidBodyComponent.h>
#include <core/app.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/topology/box.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/colliderAsset.h>
#include <physics/shapes/collisionHull.h>
#include <scene/level.h>

#include <vector>

namespace
{
ConvexHull MakeBox( const Vec3& min, const Vec3& max )
{
	std::vector<Vec3> points( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( min, max, points.data() );
	return ConvexHull( points );
}

std::vector<ColliderPiece> MakePieces()
{
	ColliderPiece first;
	first.hull                = MakeBox( Vec3( -0.1f, 0.2f, -0.3f ), Vec3( 1.0f / 3.0f, 2.0f, 0.7f ) );
	first.settings.maxCorners = 17;
	first.settings.fit        = 0.3f;
	first.settings.pinned     = { Vec3( 0.1f, 0.2f, 0.3f ) };
	first.settings.cuts       = { ColliderCut{ 3, 0.15f }, ColliderCut{ 0, 0.4f } };
	first.settings.planes     = { Plane( Vec3( 1.0f, 2.0f, 3.0f ), 4.0f ), Plane( -Vec3::V_Up, 0.5f ) };
	first.settings.meshes     = { "Body", "Left \"ear\"" };

	ColliderPiece second;
	second.hull    = ConvexHull( { Vec3::V_Zero, Vec3::V_Right, Vec3::V_Up, Vec3::V_Back } );
	second.density = 2.5f;
	second.flags   = CollisionFlags{ 4, 8, 3 };
	return { first, second };
}

class CompoundComponentTests : public testing::Test
{
protected:
	void SetUp() override
	{
		ColliderPiece piece;
		piece.hull = MakeBox( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 3.0f, 2.0f ) );
		ASSERT_TRUE( ColliderAsset::WriteFile( m_Directory.PathTo( "colliders/block.collider" ), { piece } ) );
		ASSERT_TRUE( ColliderAsset::WriteFile( m_Directory.PathTo( "colliders/pieces.collider" ), MakePieces() ) );
		ASSERT_TRUE( App::GetSession().Init( "", "", m_Directory.GetPath() ) );
		m_Entity   = m_Level.CreateEntity( "Block" );
		m_Collider = m_Entity->AddComponent<ColliderComponent>();
		m_Collider->SetCompound( "block" );
		ASSERT_NE( GetHull(), nullptr );
	}
	void TearDown() override { App::GetSession().Shutdown(); }

	// Note: Of a piece, null without it
	const CollisionHull* GetHull( u32 piece = 0 ) const
	{
		const Collider& compound = m_Collider->GetCollider();
		return piece < compound.GetPieceCount() ? static_cast<const HullCollider&>( compound.GetPiece( piece ) ).GetHull() : nullptr;
	}

	// Note: Every corner is where the entity puts the box's
	void ExpectAtEntity() const
	{
		const Matrix44 toWorld = GetMatrix44FromScaledTransform( m_Entity->GetTransform() );
		for( u32 i = 0; i < BoxTopology::kVertexCount; ++i )
		{
			const Vec3 corner( i & 1 ? 2.0f : 1.0f, i & 2 ? 3.0f : 0.0f, i & 4 ? 2.0f : 0.0f );
			const Vec3 local = TransformPoint( Inverse( m_Collider->GetCollider().GetPose() ), TransformPoint( toWorld, corner ) );

			float nearest = 1000.0f;
			for( const Vec3& other : GetHull()->GetHull().GetCorners() )
			{
				nearest = Min( nearest, local.Distance( other ) );
			}
			EXPECT_NEAR( nearest, 0.0f, 1e-3f );
		}
	}

	ScopedTempDir             m_Directory;
	Level                     m_Level;
	Entity*                   m_Entity = nullptr;
	shared<ColliderComponent> m_Collider;
};
} // namespace

TEST( ColliderAssetTests, LoadsAsItWasSaved )
{
	const std::vector<ColliderPiece> saved = MakePieces();
	const ScopedTempDir              directory;
	ASSERT_TRUE( ColliderAsset::WriteFile( directory.PathTo( "colliders/both.collider" ), saved ) );

	ColliderAsset asset( directory.PathTo( "colliders/both.collider" ) );
	ASSERT_TRUE( asset.Load() );
	const std::vector<ColliderPiece>& loaded = asset.GetPieces();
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

	const ColliderSettings& settings = loaded[0].settings;
	EXPECT_EQ( settings.maxCorners, 17u );
	EXPECT_EQ( settings.fit, 0.3f );
	EXPECT_TRUE( settings.pinned == saved[0].settings.pinned );
	ASSERT_EQ( settings.cuts.size(), 2u );
	EXPECT_EQ( settings.cuts[1].side, 0u );
	EXPECT_EQ( settings.cuts[1].depth, 0.4f );
	EXPECT_EQ( settings.meshes, saved[0].settings.meshes );
	EXPECT_TRUE( settings.planes == saved[0].settings.planes );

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
	std::vector<ColliderPiece> pieces = MakePieces();
	for( const char* text : { "", "[]", "{", "{\"version\": 1}", "{\"version\": 1, \"pieces\": []}", "{\"version\": 1, \"pieces\": [1]}", "{\"version\": 1, \"pieces\": [{\"corners\": [[0, 0, 0], [1, 0, 0], [0, 1, 0]], \"faces\": [[0, 1, 2]]}]}", "{\"version\": 1, \"pieces\": [{\"corners\": [[0, \"a\", 0]], \"faces\": [[0, -1]]}]}" } )
	{
		EXPECT_FALSE( ColliderAsset::ReadText( text, pieces ) ) << text;
	}
	EXPECT_EQ( pieces.size(), 2u );
	EXPECT_FALSE( ColliderAsset::ReadFile( "missing.collider", pieces ) );

	const std::string text = ColliderAsset::WriteText( pieces );
	for( const char* density : { "-1", "\"a\"" } )
	{
		std::string broken = text;
		broken.replace( broken.find( "\"density\" : 2.5" ), 15, std::string( "\"density\" : " ) + density );
		EXPECT_FALSE( ColliderAsset::ReadText( broken, pieces ) ) << density;
	}
	std::string broken = text;
	broken.replace( broken.find( "\"flags\" :" ), 9, "\"flags\" : 3, \"other\" :" );
	EXPECT_FALSE( ColliderAsset::ReadText( broken, pieces ) );

	broken = text;
	broken.replace( broken.find( "\"planes\" :" ), 10, "\"planes\" : [[0, 0, 0, 1]], \"other\" :" );
	EXPECT_FALSE( ColliderAsset::ReadText( broken, pieces ) );

	std::string newer = text;
	newer.replace( newer.find( "\"version\" : 1" ), 13, "\"version\" : 9" );
	EXPECT_FALSE( ColliderAsset::ReadText( newer, pieces ) );

	const ScopedTempDir directory;
	ColliderAsset       asset( directory.Write( "broken.collider", "{}" ) );
	LogCapture          log;
	EXPECT_FALSE( asset.Load() );
	EXPECT_TRUE( log.Contains( "error: ColliderAsset broken" ) );
}

TEST( ColliderAssetTests, WithoutSettingsItKeepsTheDefaultOnes )
{
	std::vector<ColliderPiece> pieces;
	ASSERT_TRUE( ColliderAsset::ReadText( "{\"version\": 1, \"pieces\": [{\"corners\": [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], "
	                                      "\"faces\": [[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]]}]}",
	                                      pieces ) );
	ASSERT_EQ( pieces.size(), 1u );
	EXPECT_EQ( pieces[0].settings.maxCorners, ColliderSettings().maxCorners );
	EXPECT_EQ( pieces[0].settings.fit, ColliderSettings().fit );
	EXPECT_TRUE( pieces[0].settings.planes.empty() );
	EXPECT_EQ( pieces[0].density, 1.0f );
	EXPECT_FALSE( pieces[0].flags.has_value() );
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
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	EXPECT_TRUE( IsClose( body->GetCentroid(), Vec3( 1.0f, 3.0f, -1.5f ), 1e-4f ) );

	// Note: A box of 1, 6 and 2, around the axes of the mass
	body->SetMass( 12.0f );
	const Vec3 inertia = body->GetInertia();
	EXPECT_NEAR( inertia.x + inertia.y + inertia.z, 2.0f * ( 1.0f + 36.0f + 4.0f ), 1e-2f );
	EXPECT_NEAR( Min( Min( inertia.x, inertia.y ), inertia.z ), 5.0f, 1e-2f );

	body->SetType( BodyType::Kinematic );
	body->SetAngularVelocity( Vec3( 1.0f, 2.0f, 3.0f ) );
	for( int i = 0; i < 30; ++i )
	{
		m_Level.Update( UpdateGroup::Game, m_Level.GetPhysicsWorld().GetStepTime() );
	}
	EXPECT_TRUE( IsClose( body->GetCentroid(), Vec3( 1.0f, 3.0f, -1.5f ), 1e-3f ) );

	// Note: The entity is a step behind, and goes around the center with the body
	const Vec3 center = TransformPoint( GetMatrix44FromScaledTransform( m_Entity->GetTransform() ), Vec3( 1.5f, 1.5f, 1.0f ) );
	EXPECT_TRUE( IsClose( center, body->GetCentroid(), 1e-3f ) );
	EXPECT_TRUE( IsClose( m_Entity->GetScale(), Vec3( 1.0f, 2.0f, 1.0f ), 1e-5f ) );
}

TEST_F( CompoundComponentTests, TheBodyStaysWhereTheEntityIsPut )
{
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	const Quat                 turn = GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) );
	m_Entity->SetRotation( turn );
	m_Entity->SetPosition( Vec3( 0.0f, 10.0f, 0.0f ) );
	ExpectAtEntity();
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), Vec3( 0.0f, 10.0f, 0.0f ), 1e-5f ) );
	EXPECT_NEAR( fabsf( m_Entity->GetRotation().Dot( turn ) ), 1.0f, 1e-5f );
}

TEST_F( CompoundComponentTests, AMissingColliderOnlyLogsIt )
{
	LogCapture log;
	m_Collider->SetCompound( "missing" );
	EXPECT_EQ( GetHull(), nullptr );
	EXPECT_TRUE( log.Contains( "ColliderComponent: failed to load missing" ) );

	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	EXPECT_GT( body->GetInertia().x, 0.0f );
}

TEST_F( CompoundComponentTests, EveryPieceOfItsFileIsThere )
{
	LogCapture log;
	m_Collider->SetCompound( "pieces" );
	const std::vector<ColliderPiece> pieces = MakePieces();
	ASSERT_EQ( m_Collider->GetCollider().GetPieceCount(), 2u );
	for( u32 i = 0; i < 2; ++i )
	{
		EXPECT_NEAR( GetHull( i )->GetMass().volume, pieces[i].hull.GetVolume(), 1e-3f );
	}
	EXPECT_FALSE( log.Contains( "error" ) );

	// Note: The center of mass counts their densities
	const float firstMass  = pieces[0].hull.GetVolume();
	const float secondMass = pieces[1].hull.GetVolume() * pieces[1].density;
	const Vec3  expected   = ( CollisionHull( pieces[0].hull ).GetMass().centroid * Scalar( firstMass ) + CollisionHull( pieces[1].hull ).GetMass().centroid * Scalar( secondMass ) ) * Scalar( 1.0f / ( firstMass + secondMass ) );
	EXPECT_TRUE( IsClose( m_Collider->GetCollider().GetCentroid(), expected, 1e-4f ) );

	// Note: Again with fewer, when its file changes
	m_Collider->SetCompound( "block" );
	EXPECT_EQ( m_Collider->GetCollider().GetPieceCount(), 1u );
}

TEST_F( CompoundComponentTests, APieceWithoutFlagsTakesTheComponents )
{
	m_Collider->SetCompound( "pieces" );
	const Collider& compound = m_Collider->GetCollider();
	EXPECT_EQ( compound.GetPiece( 0 ).GetCollisionFlags().types, 1u );
	EXPECT_EQ( compound.GetPiece( 1 ).GetCollisionFlags().types, 4u );

	m_Collider->SetCollisionFlags( CollisionFlags{ 2, 16, 0 } );
	EXPECT_EQ( compound.GetPiece( 0 ).GetCollisionFlags().types, 2u );
	EXPECT_EQ( compound.GetPiece( 0 ).GetCollisionFlags().resolve, 16u );
	EXPECT_EQ( compound.GetPiece( 1 ).GetCollisionFlags().types, 4u );
	EXPECT_EQ( compound.GetPiece( 1 ).GetCollisionFlags().resolve, 8u );
	EXPECT_EQ( compound.GetCollisionFlags().types, 6u );

	// Note: Also after its pieces are made again
	m_Entity->SetScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	EXPECT_EQ( compound.GetPiece( 0 ).GetCollisionFlags().types, 2u );
	EXPECT_EQ( compound.GetPiece( 1 ).GetCollisionFlags().types, 4u );
}

// Note: Levels save the number
TEST_F( CompoundComponentTests, ALevelSavedWithAHullHasACompound )
{
	EXPECT_EQ( static_cast<int>( ColliderType::Compound ), 4 );
	EXPECT_EQ( static_cast<int>( ColliderType::Cylinder ), 5 );
}

TEST_F( CompoundComponentTests, FallsOnAFloorOfItsLevel )
{
	m_Entity->SetPosition( Vec3( 0.0f, 0.5f, 0.0f ) );
	m_Entity->AddComponent<RigidBodyComponent>();

	// Note: Its box is one unit across before the scale
	Entity* floor = m_Level.CreateEntity( "Floor" );
	floor->AddComponent<ColliderComponent>();
	floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );
	floor->SetScale( Vec3( 20.0f, 1.0f, 20.0f ) );

	PhysicsWorld& world = m_Level.GetPhysicsWorld();
	for( int i = 0; i < 180; ++i )
	{
		m_Level.Update( UpdateGroup::Game, world.GetStepTime() );
	}
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), Vec3::V_Zero, 0.01f ) );
	ExpectAtEntity();

	// Note: The block goes from 1 to 2 along X and up to 3
	QueryHit hit;
	ASSERT_TRUE( world.Raycast( Ray( Vec3( 1.5f, 10.0f, 1.0f ), Vec3::V_Down ), 20.0f, hit ) );
	EXPECT_EQ( hit.collider, &m_Collider->GetCollider() );
	EXPECT_NEAR( hit.distance, 7.0f, 0.01f );

	SphereCollider ball( 0.5f );
	ball.SetPose( RigidTransform( Vec3( 0.6f, 1.5f, 1.0f ), Quat::V_Identity ) );
	EXPECT_EQ( world.Overlap( ball ).size(), 1u );
	ball.SetPose( RigidTransform( Vec3( 0.4f, 1.5f, 1.0f ), Quat::V_Identity ) );
	EXPECT_TRUE( world.Overlap( ball ).empty() );
}
