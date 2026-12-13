#include "testHelpers.h"

#include "testComponents.h"

#include <gfx/color.h>
#include <scene/level.h>
#include <system/rtti.h>

#include <filesystem>
#include <fstream>
#include <vector>

namespace
{
void CollectColors( const Json::Value& value, std::vector<Color>& outColors )
{
	if( value.isObject() )
	{
		for( const std::string& name : value.getMemberNames() )
		{
			if( name == "m_Color" )
			{
				Color color;
				EXPECT_TRUE( rtti::ValueFromJson( value[name], color ) ) << value[name].toStyledString();
				outColors.push_back( color );
			}
			else
			{
				CollectColors( value[name], outColors );
			}
		}
	}
	else if( value.isArray() )
	{
		for( const Json::Value& element : value )
		{
			CollectColors( element, outColors );
		}
	}
}

std::string SaveTestLevel( const ScopedTempDir& directory )
{
	Level level;

	Entity* player = level.CreateEntity( "Player" );
	player->SetPosition( Vec3( 1.0f, 2.0f, 3.0f ) );
	player->AddComponent<HealthComponent>( 42 );
	player->AddComponent<ArmorComponent>();

	level.CreateEntity( "Empty" );

	const std::string path = directory.PathTo( "test.lvl" );
	EXPECT_TRUE( level.SaveAs( path ) );
	return path;
}

struct Called
{
	int number = 0;
};

// Writes down each Called it hears, and answers a 0 with another one
class CalledListener : public EventListener
{
public:
	CalledListener( Entity* entity, std::vector<int>& numbers )
	    : m_Entity( entity ), m_Numbers( numbers )
	{
		Subscribe( entity, &CalledListener::OnCalled );
	}

	void OnCalled( const Called& event )
	{
		m_Numbers.push_back( event.number );
		if( event.number == 0 )
		{
			m_Entity->QueueEvent( Called{ 100 } );
		}
	}

private:
	Entity*           m_Entity = nullptr;
	std::vector<int>& m_Numbers;
};
} // namespace

TEST( LevelTests, DefaultLevelIsNew )
{
	Level level;

	EXPECT_TRUE( level.IsNew() );
}

TEST( LevelTests, CreateEntityAssignsUniqueIdsAndNames )
{
	Level level;

	Entity* first  = level.CreateEntity( "First" );
	Entity* second = level.CreateEntity( "Second" );

	EXPECT_NE( first->GetId(), second->GetId() );
	EXPECT_EQ( first->GetName(), "First" );
	EXPECT_EQ( second->GetLevel(), &level );
}

TEST( LevelTests, FindEntityById )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	const Level& constLevel = level;
	EXPECT_EQ( level.FindEntity( entity->GetId() ), entity );
	EXPECT_EQ( constLevel.FindEntity( entity->GetId() ), entity );
	EXPECT_EQ( level.FindEntity( 12345 ), nullptr );
}

TEST( LevelTests, RemoveEntityRemovesOnlyThatEntity )
{
	Level   level;
	Entity* removed = level.CreateEntity( "Removed" );
	Entity* kept    = level.CreateEntity( "Kept" );

	const u64 removedId = removed->GetId();

	EXPECT_TRUE( level.RemoveEntity( removedId ) );

	EXPECT_EQ( level.FindEntity( removedId ), nullptr );
	EXPECT_EQ( level.FindEntity( kept->GetId() ), kept );
}

TEST( LevelTests, RemovingAnUnknownEntityFails )
{
	Level level;

	EXPECT_FALSE( level.RemoveEntity( 12345 ) );
}

TEST( LevelTests, ClearEntitiesRemovesEverythingAndRestartsIds )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	const u64               firstId   = entity->GetId();
	shared<HealthComponent> component = entity->AddComponent<HealthComponent>();

	level.ClearEntities();

	EXPECT_EQ( component->removeCount, 1 );
	EXPECT_TRUE( level.GetComponents<HealthComponent>().empty() );
	EXPECT_EQ( level.CreateEntity( "Next" )->GetId(), firstId );
}

TEST( LevelTests, UpdateReachesEveryEntity )
{
	Level level;

	shared<HealthComponent> first  = level.CreateEntity( "First" )->AddComponent<HealthComponent>();
	shared<HealthComponent> second = level.CreateEntity( "Second" )->AddComponent<HealthComponent>();

	level.Update( UpdateGroup::Game, 0.5f );

	EXPECT_EQ( first->updateCount, 1 );
	EXPECT_EQ( second->updateCount, 1 );
}

TEST( LevelTests, ASnapshotBringsBackEntitiesWithTheirIds )
{
	Level     level;
	const u64 removedId = level.CreateEntity( "Removed" )->GetId();
	Entity*   kept      = level.CreateEntity( "Kept" );
	const u64 keptId    = kept->GetId();
	kept->SetPosition( Vec3( 0.1f, 2.0f, 3.0f ) );
	kept->AddComponent<HealthComponent>( 42 );
	ASSERT_TRUE( level.RemoveEntity( removedId ) );

	LevelSnapshot snapshot;
	ASSERT_TRUE( level.TakeSnapshot( snapshot ) );

	kept->SetPosition( Vec3::V_Zero );
	kept->GetComponent<HealthComponent>()->m_Health = 1;
	const u64 addedId                               = level.CreateEntity( "Added" )->GetId();
	ASSERT_TRUE( level.RestoreSnapshot( snapshot ) );

	ASSERT_EQ( level.GetEntities().size(), 1u );
	kept = level.FindEntity( keptId );
	ASSERT_NE( kept, nullptr );
	EXPECT_EQ( kept->GetName(), "Kept" );
	EXPECT_TRUE( kept->GetPosition() == Vec3( 0.1f, 2.0f, 3.0f ) );
	EXPECT_EQ( kept->GetComponent<HealthComponent>()->m_Health, 42 );
	EXPECT_EQ( level.GetComponents<HealthComponent>().size(), 1u );
	EXPECT_EQ( level.CreateEntity( "Next" )->GetId(), addedId );
	EXPECT_TRUE( level.IsNew() );
}

TEST( LevelTests, GetComponentsSpansAllEntities )
{
	Level level;

	level.CreateEntity( "First" )->AddComponent<HealthComponent>();
	level.CreateEntity( "Second" )->AddComponent<HealthComponent>();
	level.CreateEntity( "Third" )->AddComponent<ArmorComponent>();

	EXPECT_EQ( level.GetComponents<HealthComponent>().size(), 2u );
	EXPECT_EQ( level.GetComponents<ArmorComponent>().size(), 1u );
}

TEST( LevelTests, SaveAsMarksTheLevelAsLoaded )
{
	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "level.lvl" );

	Level level;
	ASSERT_TRUE( level.SaveAs( path ) );

	EXPECT_FALSE( level.IsNew() );
	EXPECT_EQ( level.GetPath(), path );
	EXPECT_TRUE( std::filesystem::exists( path ) );
}

TEST( LevelTests, SaveAsCreatesMissingFolders )
{
	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "nested/folder/level.lvl" );

	Level level;

	EXPECT_TRUE( level.SaveAs( path ) );
	EXPECT_TRUE( std::filesystem::exists( path ) );
}

TEST( LevelTests, SaveAsRejectsEmptyPath )
{
	Level level;

	EXPECT_FALSE( level.SaveAs( "" ) );
	EXPECT_TRUE( level.IsNew() );
}

TEST( LevelTests, SaveAndLoadRestoresEntitiesAndComponents )
{
	ScopedTempDir     directory;
	const std::string path = SaveTestLevel( directory );

	Level level( path );
	ASSERT_TRUE( level.Load() );

	Entity* player = level.FindEntity( 1 );
	ASSERT_NE( player, nullptr );
	EXPECT_EQ( player->GetName(), "Player" );
	EXPECT_EQ( player->GetLevel(), &level );
	EXPECT_TRUE( player->GetPosition() == Vec3( 1.0f, 2.0f, 3.0f ) );

	HealthComponent* health = player->GetComponent<HealthComponent>();
	ASSERT_NE( health, nullptr );
	EXPECT_EQ( health->m_Health, 42 );
	EXPECT_EQ( health->GetOwner(), player );
	EXPECT_NE( player->GetComponent<ArmorComponent>(), nullptr );

	Entity* empty = level.FindEntity( 2 );
	ASSERT_NE( empty, nullptr );
	EXPECT_EQ( empty->GetName(), "Empty" );
	EXPECT_TRUE( empty->GetComponents().empty() );

	EXPECT_EQ( level.GetComponents<HealthComponent>().size(), 1u );
}

TEST( LevelTests, TheSandboxSponzaLevelsColorsStillRead )
{
	// Note: The level also needs the sandbox's own components, so its colors are read alone
	std::ifstream file( GAIA3_ASSETS_PATH "../../samples/sandbox/assets/levels/sponza.lvl" );
	ASSERT_TRUE( file.is_open() );

	Json::Value root;
	ASSERT_TRUE( Json::parseFromStream( Json::CharReaderBuilder(), file, &root, nullptr ) );

	std::vector<Color> colors;
	CollectColors( root, colors );
	ASSERT_EQ( colors.size(), 5u );
	EXPECT_TRUE( colors[0] == Color( 1.0f, 0.95f, 0.85f ) );
}

TEST( LevelTests, EmptyLevelRoundTrips )
{
	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "empty.lvl" );

	Level saved;
	ASSERT_TRUE( saved.SaveAs( path ) );

	Level level( path );
	EXPECT_TRUE( level.Load() );
	EXPECT_EQ( level.FindEntity( 1 ), nullptr );
}

TEST( LevelTests, EntitiesCreatedAfterLoadGetNewIds )
{
	ScopedTempDir     directory;
	const std::string path = SaveTestLevel( directory );

	Level level( path );
	ASSERT_TRUE( level.Load() );

	const Entity* created = level.CreateEntity( "Created" );

	EXPECT_NE( created->GetId(), 1u );
	EXPECT_NE( created->GetId(), 2u );
}

TEST( LevelTests, ReloadingReplacesEntitiesInsteadOfDuplicating )
{
	ScopedTempDir     directory;
	const std::string path = SaveTestLevel( directory );

	Level level( path );
	ASSERT_TRUE( level.Load() );
	ASSERT_TRUE( level.Unload() );
	ASSERT_TRUE( level.Load() );

	EXPECT_EQ( level.GetComponents<HealthComponent>().size(), 1u );
	EXPECT_NE( level.FindEntity( 2 ), nullptr );
	EXPECT_EQ( level.FindEntity( 3 ), nullptr );
}

TEST( LevelTests, LoadFailsForMissingFile )
{
	ScopedTempDir directory;

	Level level( directory.PathTo( "missing.lvl" ) );

	EXPECT_FALSE( level.Load() );
	EXPECT_FALSE( level.IsLoaded() );
}

TEST( LevelTests, LoadFailsForInvalidJson )
{
	ScopedTempDir directory;

	Level level( directory.Write( "bad.lvl", "{ this is not json" ) );

	EXPECT_FALSE( level.Load() );
}

TEST( LevelTests, LoadFailsWithoutEntityList )
{
	ScopedTempDir directory;

	Level level( directory.Write( "bad.lvl", "{}" ) );

	EXPECT_FALSE( level.Load() );
}

TEST( LevelTests, LoadFailsWhenRootIsNotAnObject )
{
	ScopedTempDir directory;

	Level level( directory.Write( "bad.lvl", "[]" ) );

	EXPECT_FALSE( level.Load() );
}

TEST( LevelTests, LoadFailsForOutOfRangeNumbers )
{
	ScopedTempDir directory;

	Level level( directory.Write( "bad.lvl", R"({
		"m_Entities": [ {
			"m_Name": "Entity",
			"m_SerializedComponents": [ { "m_TypeName": "HealthComponent", "m_Data": { "m_Health": 18446744073709551615 } } ]
		} ]
	})" ) );

	EXPECT_FALSE( level.Load() );
}

TEST( LevelTests, LoadFailsForUnknownComponentTypes )
{
	ScopedTempDir directory;

	Level level( directory.Write( "bad.lvl", R"({
		"m_Entities": [ {
			"m_Name": "Entity",
			"m_SerializedComponents": [ { "m_TypeName": "NoSuchComponent", "m_Data": {} } ]
		} ]
	})" ) );

	EXPECT_FALSE( level.Load() );
}

TEST( LevelTests, UnloadRemovesEntitiesAndNotifiesComponents )
{
	ScopedTempDir     directory;
	const std::string path = SaveTestLevel( directory );

	Level level( path );
	ASSERT_TRUE( level.Load() );
	shared<HealthComponent> health = level.GetComponents<HealthComponent>()[0];

	EXPECT_TRUE( level.Unload() );

	EXPECT_TRUE( level.GetEntities().empty() );
	EXPECT_EQ( health->removeCount, 1 );
	EXPECT_TRUE( level.GetComponents<HealthComponent>().empty() );
}

TEST( LevelTests, QueuedEventsAreSentByEntityAndThenInOrder )
{
	Level            level;
	std::vector<int> numbers;
	Entity*          first  = level.CreateEntity( "First" );
	Entity*          second = level.CreateEntity( "Second" );
	Entity*          gone   = level.CreateEntity( "Gone" );
	CalledListener   onFirst( first, numbers );
	CalledListener   onSecond( second, numbers );
	CalledListener   onGone( gone, numbers );

	gone->QueueEvent( Called{ 5 } );
	second->QueueEvent( Called{ 3 } );
	first->QueueEvent( Called{ 1 } );
	second->QueueEvent( Called{ 4 } );
	first->QueueEvent( Called{ 0 } );
	EXPECT_TRUE( level.RemoveEntity( gone->GetId() ) );

	// Note: They wait while the game doesn't advance
	level.Update( UpdateGroup::Always, 0.1f );
	EXPECT_TRUE( numbers.empty() );
	level.Update( UpdateGroup::Game, 0.1f );
	EXPECT_EQ( numbers, ( std::vector<int>{ 1, 0, 3, 4 } ) );

	// Note: One queued by an event waits for the next frame
	level.Update( UpdateGroup::Game, 0.1f );
	EXPECT_EQ( numbers, ( std::vector<int>{ 1, 0, 3, 4, 100 } ) );

	// Note: Entities start again from the same ids, so nothing may be left for them
	first->QueueEvent( Called{ 6 } );
	level.ClearEntities();
	CalledListener onNew( level.CreateEntity( "New" ), numbers );
	level.Update( UpdateGroup::Game, 0.1f );
	EXPECT_EQ( numbers.size(), 5u );
}
