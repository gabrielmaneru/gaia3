#include "testHelpers.h"

#include "scene/testComponents.h"

#include <app/scene/session.h>
#include <core/model/formats/objFile.h>
#include <core/system/resourceManager.h>

TEST( WarningLogTests, MeshWithoutNormalsLoadsAndWarns )
{
	ScopedTempDir directory;
	LogCapture    log;

	ModelDefinition definition;
	ModelDrawData   data;
	EXPECT_TRUE( ObjFile::Import( directory.Write( "testMesh.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n" ), definition, data ) );

	EXPECT_TRUE( log.Contains( "has no normals" ) );
}

TEST( WarningLogTests, MeshWithNormalsDoesNotWarn )
{
	ScopedTempDir directory;
	LogCapture    log;

	ModelDefinition definition;
	ModelDrawData   data;
	EXPECT_TRUE( ObjFile::Import( directory.Write( "testMesh.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nf 1//1 2//1 3//1\n" ), definition, data ) );

	EXPECT_FALSE( log.Contains( "warning" ) );
}

TEST( WarningLogTests, MissingResourceFolderIsSkippedWithAWarning )
{
	ScopedTempDir directory;
	LogCapture    log;

	ResourceManager manager;

	EXPECT_TRUE( manager.Init( "", directory.PathTo( "missing" ) ) );
	EXPECT_TRUE( log.Contains( "warning: ResourceManager" ) );
}

TEST( WarningLogTests, MissingStartLevelFallsBackWithAWarning )
{
	ScopedTempDir directory;
	LogCapture    log;

	Session session;

	EXPECT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );
	EXPECT_TRUE( log.Contains( "warning: Session: start level testStart.lvl" ) );
}

TEST( WarningLogTests, EmptyStartLevelCreatesANewLevelWithoutWarning )
{
	ScopedTempDir directory;
	LogCapture    log;

	Session session;

	ASSERT_TRUE( session.Init( "", "", directory.GetPath() ) );

	ASSERT_NE( session.GetCurrentLevel(), nullptr );
	EXPECT_TRUE( session.GetCurrentLevel()->IsNew() );
	EXPECT_FALSE( log.Contains( "warning" ) );
}

TEST( InfoLogTests, ResourceScanReportsWhatItFound )
{
	ScopedTempDir directory;
	directory.Write( "testFirst.lvl", "{}" );
	directory.Write( "testSecond.lvl", "{}" );
	LogCapture log;

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );

	EXPECT_TRUE( log.Contains( "info: ResourceManager: found 2 resources" ) );
}

TEST( InfoLogTests, LoadingALevelReportsTheResourceAndEachEntity )
{
	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "testTown.lvl" );
	{
		Level   saved;
		Entity* player = saved.CreateEntity( "Player" );
		player->AddComponent<HealthComponent>();
		player->AddComponent<ArmorComponent>();
		saved.CreateEntity( "Empty" );
		ASSERT_TRUE( saved.Editor_SaveAs( path ) );
	}

	LogCapture log;

	Level level( path );
	ASSERT_TRUE( level.Load() );

	EXPECT_TRUE( log.Contains( "info: Level testTown: 2 entities" ) );
	EXPECT_TRUE( log.Contains( "Entity Player: 2 components" ) );
	EXPECT_TRUE( log.Contains( "Entity Empty: 0 components" ) );
	EXPECT_TRUE( log.Contains( "info: Loaded resource " + path ) );
}

TEST( InfoLogTests, SavingALevelReportsTheResource )
{
	ScopedTempDir directory;
	LogCapture    log;

	Level level;
	ASSERT_TRUE( level.Editor_SaveAs( directory.PathTo( "testSaved.lvl" ) ) );

	EXPECT_TRUE( log.Contains( "info: Saved resource" ) );
}

TEST( ErrorLogTests, LoadingAMissingLevelReportsTheFailure )
{
	ScopedTempDir directory;
	LogCapture    log;

	Level level( directory.PathTo( "missing.lvl" ) );

	EXPECT_FALSE( level.Load() );
	EXPECT_TRUE( log.Contains( "error: Level missing: failed to open" ) );
	EXPECT_TRUE( log.Contains( "error: Failed to load resource" ) );
	EXPECT_FALSE( log.Contains( "info:" ) );
}

TEST( ErrorLogTests, LoadingInvalidJsonReportsTheParserError )
{
	ScopedTempDir directory;
	LogCapture    log;

	Level level( directory.Write( "testBad.lvl", "{ not json" ) );

	EXPECT_FALSE( level.Load() );
	EXPECT_TRUE( log.Contains( "error: Level testBad: invalid JSON" ) );
}

TEST( ErrorLogTests, UnknownComponentTypesAreNamed )
{
	ScopedTempDir directory;
	LogCapture    log;

	Level level( directory.Write( "testBad.lvl", R"({
		"m_Entities": [ {
			"m_Name": "Hero",
			"m_SerializedComponents": [ { "m_TypeName": "NoSuchComponent", "m_Data": {} } ]
		} ]
	})" ) );

	EXPECT_FALSE( level.Load() );
	EXPECT_TRUE( log.Contains( "error: Entity Hero: unknown component type NoSuchComponent" ) );
	EXPECT_TRUE( log.Contains( "error: Level testBad: failed to restore the components of entity Hero" ) );
}

TEST( ErrorLogTests, InvalidPropertiesAreNamed )
{
	ScopedTempDir directory;
	LogCapture    log;

	Level level( directory.Write( "testBad.lvl", R"({
		"m_Entities": [ {
			"m_Name": "Hero",
			"m_SerializedComponents": [ { "m_TypeName": "HealthComponent", "m_Data": { "m_Health": "lots" } } ]
		} ]
	})" ) );

	EXPECT_FALSE( level.Load() );
	EXPECT_TRUE( log.Contains( "error: RTTI: invalid value for HealthComponent::m_Health" ) );
}

TEST( ErrorLogTests, BadStartLevelIsSkippedAndTheSessionContinues )
{
	ScopedTempDir directory;
	directory.Write( "testStart.lvl", "not json" );
	LogCapture log;

	Session session;

	EXPECT_TRUE( session.Init( "testStart.lvl", "", directory.GetPath() ) );
	EXPECT_TRUE( session.GetCurrentLevel()->IsNew() );
	EXPECT_TRUE( log.Contains( "error: Level testStart: invalid JSON" ) );
	EXPECT_TRUE( log.Contains( "warning: Session: start level" ) );
}

TEST( ErrorLogTests, InvalidMeshesReportTheLine )
{
	ScopedTempDir directory;
	LogCapture    log;

	const std::string path = directory.Write( "testBad.obj", "v 0 0 0\nv 0 0\n" );
	ModelDefinition   definition;
	ModelDrawData     data;

	EXPECT_FALSE( ObjFile::Import( path, definition, data ) );
	EXPECT_TRUE( log.Contains( "error: ObjFile: invalid data at " + path + ":2" ) );
}
