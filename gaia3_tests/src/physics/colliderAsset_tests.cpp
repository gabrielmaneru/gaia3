#include "testHelpers.h"

#include <components/rigidBodyComponent.h>
#include <core/app.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/topology/box.h>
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
	first.settings.meshes     = { "Body", "Left \"ear\"" };

	ColliderPiece second;
	second.hull = ConvexHull( { Vec3::V_Zero, Vec3::V_Right, Vec3::V_Up, Vec3::V_Back } );
	return { first, second };
}

class HullColliderTests : public testing::Test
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
		m_Collider->SetHull( "block" );
		ASSERT_NE( GetHull(), nullptr );
	}
	void TearDown() override { App::GetSession().Shutdown(); }

	const CollisionHull* GetHull() const { return static_cast<const HullCollider&>( m_Collider->GetCollider() ).GetHull(); }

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

	std::string newer = ColliderAsset::WriteText( pieces );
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
}

TEST( CollisionHullTests, IsAroundItsCenterOfMassAndAlongItsAxes )
{
	const Quat          turn   = GetQuatFromEuler( Vec3( 20.0f, 40.0f, 60.0f ) );
	const Matrix44      turned = MakeTranslation( Vec3( 3.0f, 4.0f, 5.0f ) ) * MakeRotation( turn );
	const CollisionHull hull( MakeBox( Vec3( -1.0f, -2.0f, -3.0f ), Vec3( 1.0f, 2.0f, 3.0f ) ).Transformed( turned ) );

	// Note: A box again, with its sides in whichever order
	const Vec3 size = hull.GetHull().GetBounds().GetSize();
	EXPECT_TRUE( IsClose( hull.GetMass().center, Vec3( 3.0f, 4.0f, 5.0f ), 1e-4f ) );
	EXPECT_TRUE( IsClose( hull.GetHull().GetBounds().GetCenter(), Vec3::V_Zero, 1e-4f ) );
	EXPECT_NEAR( size.x + size.y + size.z, 12.0f, 1e-2f );
	EXPECT_NEAR( size.x * size.y * size.z, 48.0f, 1e-1f );
	EXPECT_NEAR( hull.GetHull().GetVolume(), 48.0f, 1e-2f );
}

TEST_F( HullColliderTests, ItsCornersAreWhereTheEntityPutsThem )
{
	ExpectAtEntity();
	m_Entity->SetPosition( Vec3( 5.0f, 6.0f, 7.0f ) );
	m_Entity->SetRotation( GetQuatFromEuler( Vec3( 30.0f, 50.0f, 70.0f ) ) );
	ExpectAtEntity();
	m_Entity->SetScale( Vec3( 2.0f, 1.0f, -3.0f ) );
	ExpectAtEntity();
	EXPECT_NEAR( GetHull()->GetMass().volume, 36.0f, 1e-2f );
}

TEST_F( HullColliderTests, ABodyTurnsAroundItsCenterOfMass )
{
	m_Entity->SetScale( Vec3( 1.0f, 2.0f, 1.0f ) );
	m_Entity->SetRotation( GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	EXPECT_TRUE( IsClose( body->GetCenter(), Vec3( 1.0f, 3.0f, -1.5f ), 1e-4f ) );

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
	EXPECT_TRUE( IsClose( body->GetCenter(), Vec3( 1.0f, 3.0f, -1.5f ), 1e-3f ) );

	// Note: The entity is a step behind, and goes around the center with the body
	const Vec3 center = TransformPoint( GetMatrix44FromScaledTransform( m_Entity->GetTransform() ), Vec3( 1.5f, 1.5f, 1.0f ) );
	EXPECT_TRUE( IsClose( center, body->GetCenter(), 1e-3f ) );
	EXPECT_TRUE( IsClose( m_Entity->GetScale(), Vec3( 1.0f, 2.0f, 1.0f ), 1e-5f ) );
}

TEST_F( HullColliderTests, TheBodyStaysWhereTheEntityIsPut )
{
	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	const Quat                 turn = GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) );
	m_Entity->SetRotation( turn );
	m_Entity->SetPosition( Vec3( 0.0f, 10.0f, 0.0f ) );
	ExpectAtEntity();
	EXPECT_TRUE( IsClose( m_Entity->GetPosition(), Vec3( 0.0f, 10.0f, 0.0f ), 1e-5f ) );
	EXPECT_NEAR( fabsf( m_Entity->GetRotation().Dot( turn ) ), 1.0f, 1e-5f );
}

TEST_F( HullColliderTests, AMissingColliderOnlyLogsIt )
{
	LogCapture log;
	m_Collider->SetHull( "missing" );
	EXPECT_EQ( GetHull(), nullptr );
	EXPECT_TRUE( log.Contains( "ColliderComponent: failed to load missing" ) );

	shared<RigidBodyComponent> body = m_Entity->AddComponent<RigidBodyComponent>();
	EXPECT_GT( body->GetInertia().x, 0.0f );
}

TEST_F( HullColliderTests, OnlyTheFirstOfSeveralPiecesIsUsed )
{
	LogCapture log;
	m_Collider->SetHull( "pieces" );
	ASSERT_NE( GetHull(), nullptr );
	EXPECT_NEAR( GetHull()->GetMass().volume, MakePieces()[0].hull.GetVolume(), 1e-3f );
	EXPECT_TRUE( log.Contains( "ColliderComponent: pieces has 2 pieces" ) );
}

TEST_F( HullColliderTests, FallsOnAFloorOfItsLevel )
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
