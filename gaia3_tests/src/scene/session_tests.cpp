#include "testHelpers.h"

#include "testComponents.h"

#include <app/components/cameraComponent.h>
#include <app/components/physicsComponent.h>
#include <app/scene/session.h>
#include <core/gfx/material.h>
#include <core/gfx/model.h>
#include <core/gfx/shader.h>
#include <core/gfx/texture.h>
#include <core/physics/physicsActor.h>
#include <core/system/time.h>

#include <filesystem>

namespace
{
void SaveLevelWithEntity( const std::string& path, std::string_view entityName )
{
	Level level;
	level.CreateEntity( entityName );
	ASSERT_TRUE( level.Editor_SaveAs( path ) );
}
} // namespace

TEST( SessionTests, MissingStartLevelCreatesANewLevel )
{
	ScopedTempDir directory;

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );

	ASSERT_NE( session.GetCurrentLevel(), nullptr );
	EXPECT_TRUE( session.GetCurrentLevel()->IsNew() );
}

TEST( SessionTests, ExistingStartLevelIsLoaded )
{
	ScopedTempDir directory;
	{
		Level level;
		level.CreateEntity( "Saved" );
		ASSERT_TRUE( level.Editor_SaveAs( directory.PathTo( "testStart.lvl" ) ) );
	}

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );

	Level* level = session.GetCurrentLevel();
	ASSERT_NE( level, nullptr );
	EXPECT_TRUE( level->IsLoaded() );
	ASSERT_NE( level->FindEntity( 1 ), nullptr );
	EXPECT_EQ( level->FindEntity( 1 )->GetName(), "Saved" );
}

TEST( SessionTests, UnreadableStartLevelFallsBackToANewLevel )
{
	ScopedTempDir directory;
	directory.Write( "testStart.lvl", "not json" );

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );

	ASSERT_NE( session.GetCurrentLevel(), nullptr );
	EXPECT_TRUE( session.GetCurrentLevel()->IsNew() );
}

TEST( SessionTests, SaveCurrentLevelAsWritesAndRegistersTheLevel )
{
	ScopedTempDir directory;

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );

	EXPECT_TRUE( session.Editor_SaveCurrentLevelAs( "testSaved.lvl" ) );

	EXPECT_FALSE( session.GetCurrentLevel()->IsNew() );
	EXPECT_TRUE( std::filesystem::exists( directory.PathTo( "levels/testSaved.lvl" ) ) );

	const shared<Level> found = session.GetResourceManager().FindResource<Level>( "testSaved" );
	EXPECT_EQ( found.get(), session.GetCurrentLevel() );
}

TEST( SessionTests, LevelsInTheLevelsFolderAreFoundByName )
{
	ScopedTempDir directory;
	SaveLevelWithEntity( directory.PathTo( "levels/testTown.lvl" ), "Saved" );

	Session session;
	ASSERT_TRUE( session.Init( "testTown", "", directory.GetPath() ) );

	EXPECT_EQ( session.GetCurrentLevel()->GetEntities().size(), 1u );

	const std::vector<std::string> expected = { "testTown" };
	EXPECT_EQ( session.GetResourceManager().GetResourceNames<Level>(), expected );
}

TEST( SessionTests, LevelsInAnotherFolderLoadByNameOrPath )
{
	ScopedTempDir directory;
	SaveLevelWithEntity( directory.PathTo( "models/testStray.lvl" ), "Saved" );

	Session session;
	ASSERT_TRUE( session.Init( "", "", directory.GetPath() ) );

	const std::vector<std::string> expected = { "testStray" };
	EXPECT_EQ( session.GetResourceManager().GetResourceNames<Level>(), expected );

	for( const char* name : { "testStray", "models/testStray" } )
	{
		ASSERT_TRUE( session.OpenLevel( name ) ) << name;
		EXPECT_EQ( session.GetCurrentLevel()->GetEntities().size(), 1u ) << name;
	}
}

TEST( SessionTests, SavingALevelFromAnotherFolderKeepsItThere )
{
	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "models/testStray.lvl" );
	SaveLevelWithEntity( path, "Saved" );

	Session session;
	ASSERT_TRUE( session.Init( "models/testStray", "", directory.GetPath() ) );
	session.GetCurrentLevel()->CreateEntity( "Added" );

	EXPECT_TRUE( session.Editor_SaveCurrentLevel() );

	EXPECT_FALSE( std::filesystem::exists( directory.PathTo( "levels/testStray.lvl" ) ) );

	Level reloaded( path );
	ASSERT_TRUE( reloaded.Load() );
	EXPECT_EQ( reloaded.GetEntities().size(), 2u );
}

TEST( SessionTests, ShadersMaterialsAndTexturesHaveTheirOwnFolders )
{
	ScopedTempDir directory;
	directory.Write( "shaders/testLit.glsl", "" );
	directory.Write( "materials/testBricks.mtl", "" );
	directory.Write( "textures/testBricks.png", "" );
	directory.Write( "textures/testGrass.jpg", "" );
	directory.Write( "textures/testSky.jpeg", "" );
	directory.Write( "textures/error.bmp", "" );

	Session session;
	ASSERT_TRUE( session.Init( "", "", directory.GetPath() ) );

	ResourceManager& manager = session.GetResourceManager();
	EXPECT_EQ( manager.GetResourceNames<Shader>(), ( std::vector<std::string>{ "testLit" } ) );
	EXPECT_EQ( manager.GetResourceNames<Material>(), ( std::vector<std::string>{ "testBricks" } ) );
	EXPECT_EQ( manager.GetResourceNames<Texture>(), ( std::vector<std::string>{ "error", "testBricks", "testGrass", "testSky" } ) );
}

TEST( SessionTests, EveryEngineResourceTypeIsRegistered )
{
	for( const char* extension : { ".obj", ".lvl", ".glsl", ".mtl", ".bmp", ".png", ".jpg", ".jpeg", ".tga" } )
	{
		EXPECT_NE( Resource::FindResourceTypeByExtension( extension ), nullptr ) << extension;
	}
}

TEST( SessionTests, MaterialLibrariesAreNamedAfterTheirFile )
{
	ScopedTempDir directory;
	directory.Write( "materials/testHouse.mtl", "newmtl floor\nKd 1 0 0\nnewmtl arch\nKd 0 1 0\n" );
	directory.Write( "materials/testCastle.mtl", "newmtl floor\n" );

	Session session;
	ASSERT_TRUE( session.Init( "", "", directory.GetPath() ) );

	ResourceManager& manager = session.GetResourceManager();
	EXPECT_EQ( manager.GetResourceNames<Material>(), ( std::vector<std::string>{ "testCastle", "testHouse" } ) );
	EXPECT_EQ( manager.FindResource<Material>( "floor" ), nullptr );
}

TEST( SessionTests, MaterialLibrariesNextToAModelAreFoundByName )
{
	ScopedTempDir directory;
	directory.Write( "models/testHouse.mtl", "newmtl floor\n" );

	Session session;
	ASSERT_TRUE( session.Init( "", "", directory.GetPath() ) );

	ResourceManager& manager = session.GetResourceManager();
	EXPECT_EQ( manager.GetResourceNames<Material>(), ( std::vector<std::string>{ "testHouse" } ) );
	EXPECT_NE( manager.FindResource<Material>( "testHouse" ), nullptr );
}

TEST( SessionTests, TexturesAreFoundByTheFileNameAMaterialUses )
{
	ScopedTempDir directory;
	directory.Write( "textures/error.bmp", "" );

	Session session;
	ASSERT_TRUE( session.Init( "", "", directory.GetPath() ) );

	ResourceManager&      manager = session.GetResourceManager();
	const shared<Texture> texture = manager.FindResource<Texture>( "error" );
	ASSERT_NE( texture, nullptr );
	EXPECT_EQ( manager.FindResource<Texture>( "error.bmp" ), texture );
	EXPECT_EQ( manager.FindResource<Texture>( "../textures/error.bmp" ), texture );
}

TEST( SessionTests, ModelsInTheModelsFolderAreFoundByName )
{
	ScopedTempDir directory;
	directory.Write( "models/testCube.obj", "" );

	Session session;
	ASSERT_TRUE( session.Init( "", "", directory.GetPath() ) );

	ResourceManager& manager = session.GetResourceManager();

	const std::vector<std::string> expected = { "testCube" };
	EXPECT_EQ( manager.GetResourceNames<Model>(), expected );
	EXPECT_NE( manager.FindResource<Model>( "testCube" ), nullptr );
	EXPECT_EQ( manager.FindResource<Model>( "models/testCube" ), manager.FindResource<Model>( "testCube" ) );
}

TEST( SessionTests, SaveFailsWithoutALevel )
{
	Session session;

	EXPECT_FALSE( session.Editor_SaveCurrentLevelAs( "testSaved.lvl" ) );
}

TEST( SessionTests, ShutdownReleasesTheLevel )
{
	ScopedTempDir directory;

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );

	session.Shutdown();

	EXPECT_EQ( session.GetCurrentLevel(), nullptr );
}

TEST( SessionTests, OpenLevelSwitchesTheCurrentLevel )
{
	ScopedTempDir directory;
	SaveLevelWithEntity( directory.PathTo( "testOther.lvl" ), "Other" );

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );

	EXPECT_TRUE( session.OpenLevel( "testOther" ) );

	ASSERT_NE( session.GetCurrentLevel()->FindEntity( 1 ), nullptr );
	EXPECT_EQ( session.GetCurrentLevel()->FindEntity( 1 )->GetName(), "Other" );
}

TEST( SessionTests, OpenLevelUnloadsThePreviousLevel )
{
	ScopedTempDir directory;
	SaveLevelWithEntity( directory.PathTo( "testFirst.lvl" ), "First" );
	SaveLevelWithEntity( directory.PathTo( "testSecond.lvl" ), "Second" );

	Session session;
	ASSERT_TRUE( session.Init( "testFirst.lvl", "", directory.GetPath() ) );
	const shared<Level> first = session.GetResourceManager().FindResource<Level>( "testFirst" );

	ASSERT_TRUE( session.OpenLevel( "testSecond" ) );

	EXPECT_FALSE( first->IsLoaded() );
	EXPECT_TRUE( first->GetEntities().empty() );
}

TEST( SessionTests, PreviousLevelCanBeOpenedAgain )
{
	ScopedTempDir directory;
	SaveLevelWithEntity( directory.PathTo( "testFirst.lvl" ), "First" );
	SaveLevelWithEntity( directory.PathTo( "testSecond.lvl" ), "Second" );

	Session session;
	ASSERT_TRUE( session.Init( "testFirst.lvl", "", directory.GetPath() ) );
	ASSERT_TRUE( session.OpenLevel( "testSecond" ) );

	EXPECT_TRUE( session.OpenLevel( "testFirst" ) );

	ASSERT_NE( session.GetCurrentLevel()->FindEntity( 1 ), nullptr );
	EXPECT_EQ( session.GetCurrentLevel()->FindEntity( 1 )->GetName(), "First" );
}

TEST( SessionTests, OpeningTheCurrentLevelKeepsItsState )
{
	ScopedTempDir directory;
	SaveLevelWithEntity( directory.PathTo( "testStart.lvl" ), "Saved" );

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );
	session.GetCurrentLevel()->CreateEntity( "Unsaved" );

	EXPECT_TRUE( session.OpenLevel( "testStart" ) );

	EXPECT_NE( session.GetCurrentLevel()->FindEntity( 2 ), nullptr );
}

TEST( SessionTests, FailedOpenKeepsTheCurrentLevel )
{
	ScopedTempDir directory;
	SaveLevelWithEntity( directory.PathTo( "testStart.lvl" ), "Saved" );
	directory.Write( "testBroken.lvl", "not json" );

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );

	EXPECT_FALSE( session.OpenLevel( "testBroken" ) );
	EXPECT_FALSE( session.OpenLevel( "missing" ) );

	ASSERT_NE( session.GetCurrentLevel()->FindEntity( 1 ), nullptr );
	EXPECT_EQ( session.GetCurrentLevel()->FindEntity( 1 )->GetName(), "Saved" );
}

TEST( SessionTests, LevelSavedUnderANewNameCanStillBeOpenedFromItsOldFile )
{
	ScopedTempDir directory;
	SaveLevelWithEntity( directory.PathTo( "testStart.lvl" ), "Original" );

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );
	session.GetCurrentLevel()->CreateEntity( "Added" );
	ASSERT_TRUE( session.Editor_SaveCurrentLevelAs( "testCopy.lvl" ) );

	EXPECT_TRUE( session.OpenLevel( "testStart" ) );

	EXPECT_EQ( session.GetCurrentLevel()->GetEntities().size(), 1u );
}

TEST( SessionTests, SaveCurrentLevelNeedsAnExistingFile )
{
	ScopedTempDir directory;

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );

	EXPECT_FALSE( session.Editor_SaveCurrentLevel() );
	EXPECT_TRUE( session.GetCurrentLevel()->IsNew() );
}

TEST( SessionTests, SaveCurrentLevelWritesChangesToItsFile )
{
	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "testStart.lvl" );
	SaveLevelWithEntity( path, "Saved" );

	Session session;
	ASSERT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );
	session.GetCurrentLevel()->CreateEntity( "Added" );

	EXPECT_TRUE( session.Editor_SaveCurrentLevel() );

	Level reloaded( path );
	ASSERT_TRUE( reloaded.Load() );
	EXPECT_EQ( reloaded.GetEntities().size(), 2u );
}

namespace
{
class PlayTests : public testing::Test
{
protected:
	void SetUp() override
	{
		Time::Start();
		ASSERT_TRUE( m_Session.Init( "", "", m_Directory.GetPath() ) );

		Entity* player = GetLevel().CreateEntity( "Player" );
		m_PlayerId     = player->GetId();
		player->AddComponent<HealthComponent>();
		player->AddComponent<ArmorComponent>();
	}

	void TearDown() override { Time::Start(); }

	void RunFrame( float seconds )
	{
		Time::Advance( seconds );
		m_Session.Update();
	}

	Level&           GetLevel() { return *m_Session.GetCurrentLevel(); }
	Entity&          GetPlayer() { return *GetLevel().FindEntity( m_PlayerId ); }
	HealthComponent& GetHealth() { return *GetPlayer().GetComponent<HealthComponent>(); }
	ArmorComponent&  GetArmor() { return *GetPlayer().GetComponent<ArmorComponent>(); }

	ScopedTempDir m_Directory;
	Session       m_Session;
	u64           m_PlayerId = 0;
};
} // namespace

TEST_F( PlayTests, AStoppedGameOnlyHasTheEditorsUpdate )
{
	EXPECT_EQ( m_Session.GetPlayState(), PlayState::Stopped );
	RunFrame( 0.05f );

	EXPECT_EQ( GetHealth().updateCount, 0 );
	EXPECT_EQ( GetArmor().updateCount, 1 );
}

TEST_F( PlayTests, APlayingGameAdvancesByTheFrameTime )
{
	ASSERT_TRUE( m_Session.Play() );
	RunFrame( 0.05f );

	EXPECT_EQ( GetHealth().updateCount, 1 );
	EXPECT_FLOAT_EQ( GetHealth().updatedTime, 0.05f );
	EXPECT_EQ( GetArmor().updateCount, 0 );
}

TEST_F( PlayTests, StepAdvancesAPausedGameOnce )
{
	ASSERT_TRUE( m_Session.Play() );
	m_Session.Pause();
	RunFrame( 0.05f );
	EXPECT_EQ( GetHealth().updateCount, 0 );

	m_Session.Editor_Step();
	RunFrame( 0.05f );
	RunFrame( 0.05f );
	EXPECT_EQ( GetHealth().updateCount, 1 );
	EXPECT_FLOAT_EQ( GetHealth().updatedTime, Session::kStepTime );
	EXPECT_EQ( GetArmor().updateCount, 2 );
	EXPECT_EQ( m_Session.GetPlayState(), PlayState::Paused );
}

TEST_F( PlayTests, StepAdvancesTheSameTimeAtAnyPhysicsRate )
{
	shared<PhysicsComponent> body = GetPlayer().AddComponent<PhysicsComponent>();
	body->SetBodyType( BodyType::Kinematic );
	body->GetOwner()->GetActor()->SetLinearVelocity( Vec3::V_Right );
	ASSERT_TRUE( m_Session.Play() );
	m_Session.Pause();
	for( const u32 rate : { 60u, 240u } )
	{
		m_Session.SetPhysicsRate( rate );
		const float start = body->GetOwner()->GetActor()->GetCentroid().x;
		m_Session.Editor_Step();
		RunFrame( 0.05f );
		EXPECT_FLOAT_EQ( body->GetOwner()->GetActor()->GetCentroid().x - start, Session::kStepTime ) << rate;
	}
}

TEST_F( PlayTests, StoppingLeavesOnlyTheActorsOfTheLevel )
{
	GetPlayer().AddComponent<PhysicsComponent>()->SetBodyType( BodyType::Dynamic );
	ASSERT_TRUE( m_Session.Play() );
	GetLevel().CreateEntity( "Spawned" )->AddComponent<PhysicsComponent>();
	RunFrame( 0.05f );
	EXPECT_EQ( GetLevel().GetPhysicsWorld().GetActors().size(), 2u );
	EXPECT_EQ( GetLevel().GetPhysicsWorld().GetContacts().size(), 1u );

	m_Session.Editor_Stop();
	const PhysicsWorld& world = GetLevel().GetPhysicsWorld();
	ASSERT_EQ( world.GetActors().size(), 1u );
	EXPECT_TRUE( world.GetPairs().empty() );
	EXPECT_TRUE( world.GetContacts().empty() );
	EXPECT_EQ( world.GetActors()[0].get(), GetPlayer().GetActor() );
}

TEST_F( PlayTests, EveryLevelGetsThePhysicsRate )
{
	SaveLevelWithEntity( m_Directory.PathTo( "levels/testNext.lvl" ), "Next" );
	m_Session.SetPhysicsRate( 240 );
	EXPECT_FLOAT_EQ( GetLevel().GetPhysicsWorld().GetStepTime(), 1.0f / 240.0f );
	m_Session.Editor_NewLevel();
	EXPECT_FLOAT_EQ( GetLevel().GetPhysicsWorld().GetStepTime(), 1.0f / 240.0f );

	ASSERT_TRUE( m_Session.Init( "testNext", "", m_Directory.GetPath() ) );
	EXPECT_FLOAT_EQ( GetLevel().GetPhysicsWorld().GetStepTime(), 1.0f / 240.0f );
	m_Session.Editor_NewLevel();
	ASSERT_TRUE( m_Session.OpenLevel( "testNext" ) );
	EXPECT_FLOAT_EQ( GetLevel().GetPhysicsWorld().GetStepTime(), 1.0f / 240.0f );
}

TEST_F( PlayTests, PauseAndStepNeedARunningGame )
{
	m_Session.Pause();
	m_Session.Editor_Step();
	RunFrame( 0.05f );

	EXPECT_EQ( m_Session.GetPlayState(), PlayState::Stopped );
	EXPECT_EQ( GetHealth().updateCount, 0 );
}

TEST_F( PlayTests, ResumingKeepsWhatStopGoesBackTo )
{
	ASSERT_TRUE( m_Session.Play() );
	GetHealth().m_Health = 1;
	m_Session.Pause();
	ASSERT_TRUE( m_Session.Play() );
	ASSERT_TRUE( m_Session.Editor_Stop() );

	EXPECT_EQ( GetHealth().m_Health, 100 );
}

TEST_F( PlayTests, StopPutsTheLevelBack )
{
	const u64 removedId = GetLevel().CreateEntity( "Removed" )->GetId();
	ASSERT_TRUE( m_Session.Play() );

	GetPlayer().SetPosition( Vec3( 1.0f, 2.0f, 3.0f ) );
	GetHealth().m_Health = 1;
	GetLevel().CreateEntity( "Added" );
	ASSERT_TRUE( GetLevel().RemoveEntity( removedId ) );
	ASSERT_TRUE( m_Session.Editor_Stop() );

	EXPECT_EQ( m_Session.GetPlayState(), PlayState::Stopped );
	EXPECT_EQ( GetLevel().GetEntities().size(), 2u );
	EXPECT_NE( GetLevel().FindEntity( removedId ), nullptr );
	EXPECT_TRUE( GetPlayer().GetPosition() == Vec3::V_Zero );
	EXPECT_EQ( GetHealth().m_Health, 100 );
}

TEST_F( PlayTests, PlayingAgainStartsFromTheSameLevel )
{
	for( int i = 0; i < 2; ++i )
	{
		ASSERT_TRUE( m_Session.Play() );
		EXPECT_EQ( GetHealth().m_Health, 100 );

		GetHealth().m_Health = 1;
		m_Session.Pause();
		ASSERT_TRUE( m_Session.Editor_Stop() );
	}
	EXPECT_EQ( GetHealth().m_Health, 100 );
}

TEST_F( PlayTests, TheCameraStaysWhereItIs )
{
	Entity*   camera   = GetLevel().CreateEntity( "Camera" );
	const u64 cameraId = camera->GetId();
	camera->AddComponent<OrbitCameraComponent>()->SetOrbit( Vec3::V_Zero, 5.0f, 0.0f, 0.0f );

	ASSERT_TRUE( m_Session.Play() );
	const Vec3 target( 1.0f, 2.0f, 3.0f );
	camera->GetComponent<OrbitCameraComponent>()->SetOrbit( target, 8.0f, 30.0f, -20.0f );
	const Vec3 position = camera->GetPosition();

	ASSERT_TRUE( m_Session.Editor_Stop() );
	camera = GetLevel().FindEntity( cameraId );
	ASSERT_NE( camera, nullptr );
	EXPECT_TRUE( camera->GetComponent<OrbitCameraComponent>()->GetTarget() == target );
	EXPECT_LT( camera->GetPosition().Distance( position ), 1e-4f );
}

TEST_F( PlayTests, TheCameraUpdatesOnceWhateverTheGameDoes )
{
	// Note: Each update of the orbit camera places its entity again
	Entity* camera = GetLevel().CreateEntity( "Camera" );
	camera->AddComponent<OrbitCameraComponent>()->SetOrbit( Vec3::V_Zero, 5.0f, 0.0f, 0.0f );
	const Vec3 position  = camera->GetPosition();
	const auto isUpdated = [&]() {
		camera->SetPosition( Vec3( 1.0f, 2.0f, 3.0f ) );
		RunFrame( 0.05f );
		return camera->GetPosition() == position;
	};
	EXPECT_TRUE( isUpdated() );

	ASSERT_TRUE( m_Session.Play() );
	EXPECT_TRUE( isUpdated() );
	m_Session.Pause();
	EXPECT_TRUE( isUpdated() );
	m_Session.Editor_Step();
	EXPECT_TRUE( isUpdated() );
}

TEST_F( PlayTests, SavingNeedsAStoppedGame )
{
	ASSERT_TRUE( m_Session.Editor_SaveCurrentLevelAs( "testPlayed.lvl" ) );
	ASSERT_TRUE( m_Session.Play() );
	EXPECT_FALSE( m_Session.Editor_SaveCurrentLevel() );
	EXPECT_FALSE( m_Session.Editor_SaveCurrentLevelAs( "testOther.lvl" ) );
	m_Session.Pause();
	EXPECT_FALSE( m_Session.Editor_SaveCurrentLevel() );

	ASSERT_TRUE( m_Session.Editor_Stop() );
	EXPECT_TRUE( m_Session.Editor_SaveCurrentLevel() );
}

TEST_F( PlayTests, ALevelOpenedByTheGameIsTheOneStopGoesBackTo )
{
	SaveLevelWithEntity( m_Directory.PathTo( "levels/testNext.lvl" ), "Next" );
	ASSERT_TRUE( m_Session.Init( "", "", m_Directory.GetPath() ) );
	ASSERT_TRUE( m_Session.Play() );
	ASSERT_TRUE( m_Session.OpenLevel( "testNext" ) );
	EXPECT_EQ( m_Session.GetPlayState(), PlayState::Playing );

	GetLevel().ClearEntities();
	ASSERT_TRUE( m_Session.Editor_Stop() );
	ASSERT_EQ( GetLevel().GetEntities().size(), 1u );
	EXPECT_EQ( GetLevel().GetEntities()[0]->GetName(), "Next" );
}

TEST_F( PlayTests, ComponentsStillHearTheirEntityMoveAfterStop )
{
	ASSERT_TRUE( m_Session.Play() );
	ASSERT_TRUE( m_Session.Editor_Stop() );

	const size_t moveCount = GetArmor().moves.size();
	GetPlayer().SetPosition( Vec3::V_One );
	EXPECT_EQ( GetArmor().moves.size(), moveCount + 1 );
}
