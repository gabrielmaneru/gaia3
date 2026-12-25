#include "testHelpers.h"

#include "testComponents.h"

#include <app/scene/level.h>

#include <filesystem>
#include <functional>
#include <vector>

namespace
{
std::string SaveTestLevel( const ScopedTempDir& directory )
{
	Level level;

	Entity* player = level.CreateEntity( "Player" );
	player->SetPosition( Vec3( 1.0f, 2.0f, 3.0f ) );
	player->AddComponent<HealthComponent>( 42 );
	player->AddComponent<ArmorComponent>();

	level.CreateEntity( "Empty" );

	const std::string path = directory.PathTo( "test.lvl" );
	EXPECT_TRUE( level.Editor_SaveAs( path ) );
	return path;
}

struct Called
{
	int number = 0;
};

// Keeps a list of the Called events that it gets, and sends another one when it gets a 0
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

// Runs a function in its update, or when its entity gets an event
class ActingComponent : public Component
{
	RTTI_DECLARE_COMP( ActingComponent, Component )
public:
	~ActingComponent() override { ++destroyedCount; }

	void OnAddComponent() override { Subscribe( GetOwner(), &ActingComponent::OnCalled ); }
	void OnCalled( const Called& event ) { Act(); }
	void Update( float deltaTime ) override { Act(); }
	void Editor_Update( float deltaTime ) override { Act(); }

	void Act()
	{
		++actCount;
		if( actFn )
		{
			actFn();
		}

		// Note: The component still exists here, for anything that the function did
		++actCount;
	}

	static inline int     destroyedCount = 0;
	int                   actCount       = 0;
	std::function<void()> actFn;
};
RTTI_DEFINE_COMP( ActingComponent )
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

	level.Update( 0.5f );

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
	const std::string path = directory.PathTo( "testLevel.lvl" );

	Level level;
	ASSERT_TRUE( level.Editor_SaveAs( path ) );

	EXPECT_FALSE( level.IsNew() );
	EXPECT_EQ( level.GetPath(), path );
	EXPECT_TRUE( std::filesystem::exists( path ) );
}

TEST( LevelTests, SaveAsCreatesMissingFolders )
{
	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "nested/folder/testLevel.lvl" );

	Level level;

	EXPECT_TRUE( level.Editor_SaveAs( path ) );
	EXPECT_TRUE( std::filesystem::exists( path ) );
}

TEST( LevelTests, SaveAsRejectsEmptyPath )
{
	Level level;

	EXPECT_FALSE( level.Editor_SaveAs( "" ) );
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

TEST( LevelTests, EmptyLevelRoundTrips )
{
	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "testEmpty.lvl" );

	Level saved;
	ASSERT_TRUE( saved.Editor_SaveAs( path ) );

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

	Level level( directory.Write( "testBad.lvl", "{ this is not json" ) );

	EXPECT_FALSE( level.Load() );
}

TEST( LevelTests, LoadFailsWithoutEntityList )
{
	ScopedTempDir directory;

	Level level( directory.Write( "testBad.lvl", "{}" ) );

	EXPECT_FALSE( level.Load() );
}

TEST( LevelTests, LoadFailsWhenRootIsNotAnObject )
{
	ScopedTempDir directory;

	Level level( directory.Write( "testBad.lvl", "[]" ) );

	EXPECT_FALSE( level.Load() );
}

TEST( LevelTests, LoadFailsForOutOfRangeNumbers )
{
	ScopedTempDir directory;

	Level level( directory.Write( "testBad.lvl", R"({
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

	Level level( directory.Write( "testBad.lvl", R"({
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

	// Note: The events wait while the game is stopped or paused
	level.Editor_Update( 0.1f );
	EXPECT_TRUE( numbers.empty() );
	level.Update( 0.1f );
	EXPECT_EQ( numbers, ( std::vector<int>{ 1, 0, 3, 4 } ) );

	// Note: An event queued by another event waits for the next frame
	level.Update( 0.1f );
	EXPECT_EQ( numbers, ( std::vector<int>{ 1, 0, 3, 4, 100 } ) );

	// Note: The next entities use the same ids again, so no event can be left in the queue
	first->QueueEvent( Called{ 6 } );
	level.ClearEntities();
	CalledListener onNew( level.CreateEntity( "New" ), numbers );
	level.Update( 0.1f );
	EXPECT_EQ( numbers.size(), 5u );
}

// Note: Like a gun that creates its bullets
TEST( LevelTests, AnUpdateCanCreateEntities )
{
	Level                   level;
	shared<ActingComponent> gun = level.CreateEntity( "Gun" )->AddComponent<ActingComponent>();
	gun->actFn                  = [&level]() {
		for( int i = 0; i < 100; ++i )
		{
			level.CreateEntity( "Bullet" )->AddComponent<HealthComponent>();
		}
	};
	shared<HealthComponent> last = level.CreateEntity( "Last" )->AddComponent<HealthComponent>();
	level.Update( 0.1f );
	EXPECT_EQ( level.GetEntities().size(), 102u );
	EXPECT_EQ( last->updateCount, 1 );

	// Note: The new entities start to update in the next frame
	EXPECT_EQ( level.GetEntities().back()->GetComponent<HealthComponent>()->updateCount, 0 );
	gun->actFn = nullptr;
	level.Update( 0.1f );
	EXPECT_EQ( level.GetEntities().back()->GetComponent<HealthComponent>()->updateCount, 1 );
}

TEST( LevelTests, AnUpdateOrAnEventCanRemoveAnyEntity )
{
	for( const int phase : { 0, 1, 2 } )
	{
		SCOPED_TRACE( phase );
		Level                                level;
		std::vector<shared<HealthComponent>> healths;
		for( int i = 0; i < 4; ++i )
		{
			healths.push_back( level.CreateEntity( "Entity" )->AddComponent<HealthComponent>() );
		}

		// Note: Removes itself, the one before and the one after. Nothing finds them from then on, and they are destroyed after the update
		const std::vector<u64> ids   = { level.GetEntities()[0]->GetId(), level.GetEntities()[1]->GetId(), level.GetEntities()[2]->GetId() };
		Entity*                actor = level.GetEntities()[1].get();
		ActingComponent*       acts  = actor->AddComponent<ActingComponent>().get();
		const int              start = ActingComponent::destroyedCount;
		acts->actFn                  = [&level, ids, start]() {
			for( const u64 id : ids )
			{
				EXPECT_TRUE( level.RemoveEntity( id ) );
				EXPECT_FALSE( level.RemoveEntity( id ) );
				EXPECT_EQ( level.FindEntity( id ), nullptr );
			}
			EXPECT_EQ( ActingComponent::destroyedCount, start );
		};
		if( phase == 0 )
		{
			level.Update( 0.1f );
		}
		else if( phase == 1 )
		{
			level.Editor_Update( 0.1f );
		}
		else
		{
			const std::function<void()> actFn = std::move( acts->actFn );
			acts->actFn                       = [acts, actFn]() {
				acts->actFn = actFn;
			};
			actor->QueueEvent( Called{} );
			level.Update( 0.1f );
		}
		EXPECT_EQ( ActingComponent::destroyedCount, start + 1 );
		EXPECT_EQ( level.GetEntities().size(), 1u );
		EXPECT_EQ( healths[2]->updateCount, phase == 2 ? 1 : 0 );
		EXPECT_EQ( healths[3]->updateCount, phase == 1 ? 0 : 1 );
		EXPECT_EQ( healths[0]->removeCount, 1 );
	}
}

TEST( LevelTests, AComponentCanRemoveItselfOrAddOthersInItsUpdate )
{
	Level            level;
	Entity*          entity = level.CreateEntity( "Entity" );
	ActingComponent* acts   = entity->AddComponent<ActingComponent>().get();
	acts->actFn             = [entity]() {
		entity->AddComponent<HealthComponent>();
		entity->AddComponent<ArmorComponent>();
		entity->AddComponent<PotionComponent>();
		EXPECT_TRUE( entity->RemoveComponent<ActingComponent>() );
	};
	level.Update( 0.1f );
	EXPECT_EQ( entity->GetComponents().size(), 3u );
	EXPECT_FALSE( entity->HasComponent( "ActingComponent" ) );
}
