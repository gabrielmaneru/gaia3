#include "level.h"

#include <core/system/log.h>

#include <json/json.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <utility>

RTTI_DEFINE_RESOURCE( Level,
                      RTTI_RESOURCE_FOLDER( "levels" ),
                      RTTI_RESOURCE_EXTENSIONS( ".lvl" ),
                      RTTI_PROPERTY( m_Entities ) )

namespace
{
// Note: Turns "Crate (1)" into "Crate"
std::string_view RemoveCloneNumber( std::string_view name )
{
	const size_t numberStart = name.rfind( " (" );
	if( numberStart == std::string_view::npos || numberStart == 0 || name.back() != ')' )
		return name;

	const std::string_view digits   = name.substr( numberStart + 2, name.size() - numberStart - 3 );
	const bool             isNumber = !digits.empty() && std::all_of( digits.begin(), digits.end(), []( char character ) {
		return character >= '0' && character <= '9';
	} );

	return isNumber ? name.substr( 0, numberStart ) : name;
}
} // namespace

Level::Level()
    : Resource( "", ResourceState::New )
{
}

Level::Level( std::string_view path, ResourceState state )
    : Resource( path, state )
{
}

Level::~Level()
{
	ClearEntities();
}

void Level::Update( float deltaTime )
{
	m_bUpdating = true;
	for( Entity* entity : GetEntitiesToUpdate() )
	{
		if( !IsRemoved( entity ) )
		{
			entity->Update( deltaTime );
		}
	}
	m_RemovedEntities.clear();

	m_PhysicsWorld.Update( deltaTime );
	m_RemovedEntities.clear();

	SendQueuedEvents();
	m_RemovedEntities.clear();
	m_bUpdating = false;
}

std::vector<Entity*> Level::GetEntitiesToUpdate() const
{
	std::vector<Entity*> entities;
	for( const unique<Entity>& entity : m_Entities )
	{
		entities.push_back( entity.get() );
	}
	return entities;
}

bool Level::IsRemoved( const Entity* entity ) const
{
	for( const unique<Entity>& removed : m_RemovedEntities )
	{
		if( removed.get() == entity )
			return true;
	}
	return false;
}

void Level::QueueEvent( u64 entityId, std::function<void( Entity& )> sendFn )
{
	m_QueuedEvents.push_back( { entityId, std::move( sendFn ) } );
}

void Level::SendQueuedEvents()
{
	std::vector<QueuedEvent> events = std::move( m_QueuedEvents );
	m_QueuedEvents.clear();
	std::stable_sort( events.begin(), events.end(), []( const QueuedEvent& a, const QueuedEvent& b ) { return a.entityId < b.entityId; } );
	for( const QueuedEvent& event : events )
	{
		if( Entity* entity = FindEntity( event.entityId ) )
		{
			event.sendFn( *entity );
		}
	}
}

bool Level::LoadInternal()
{
	std::ifstream inputFile( GetPath().data() );
	if( !inputFile.is_open() )
	{
		GAIA_ERROR( "Level {}: failed to open {}", GetName(), GetPath() );
		return false;
	}

	Json::CharReaderBuilder readerBuilder;
	Json::Value             levelJson;
	std::string             parseErrors;
	if( !Json::parseFromStream( readerBuilder, inputFile, &levelJson, &parseErrors ) )
	{
		GAIA_ERROR( "Level {}: invalid JSON: {}", GetName(), parseErrors );
		return false;
	}

	if( !ReadJson( levelJson ) )
		return false;

	GAIA_INFO( "Level {}: {} entities", GetName(), m_Entities.size() );
	for( const unique<Entity>& entity : m_Entities )
	{
		if( entity != nullptr )
			GAIA_INFO( "  Entity {}: {} components", entity->GetName(), entity->GetComponents().size() );
	}

	return true;
}

bool Level::ReadJson( const Json::Value& levelJson )
{
	m_ComponentFactory.Clear();
	m_NextEntityId = 1;

	if( !rtti::Deserialize( *this, levelJson ) )
	{
		GAIA_ERROR( "Level {}: invalid level data", GetName() );
		return false;
	}

	const Json::Value& entitiesJson = levelJson["m_Entities"];
	if( !entitiesJson.isArray() )
	{
		GAIA_ERROR( "Level {}: missing entity list", GetName() );
		return false;
	}

	for( size_t i = 0; i < m_Entities.size(); ++i )
	{
		const unique<Entity>& entity = m_Entities[i];
		if( entity == nullptr )
			continue;

		entity->m_Id = m_NextEntityId++;

		entity->AttachToLevel( this );

		if( i >= entitiesJson.size() )
			continue;

		const Json::Value& entityJson               = entitiesJson[static_cast<Json::ArrayIndex>( i )];
		const Json::Value& serializedComponentsJson = entityJson["m_SerializedComponents"];
		if( !serializedComponentsJson.isArray() )
			continue;

		if( !entity->DeserializeComponents( serializedComponentsJson ) )
		{
			GAIA_ERROR( "Level {}: failed to restore the components of entity {}", GetName(), entity->GetName() );
			return false;
		}
	}

	return true;
}

bool Level::UnloadInternal()
{
	ClearEntities();
	return true;
}

void Level::Editor_Update( float deltaTime )
{
	m_bUpdating = true;
	for( Entity* entity : GetEntitiesToUpdate() )
	{
		if( !IsRemoved( entity ) )
		{
			entity->Editor_Update( deltaTime );
		}
	}
	m_RemovedEntities.clear();
	m_bUpdating = false;
}

bool Level::Editor_SaveAsInternal( std::string_view path )
{
	std::filesystem::path filePath( path );
	if( filePath.empty() )
	{
		GAIA_ERROR( "Level: cannot save without a path" );
		return false;
	}

	std::error_code ec;
	std::filesystem::create_directories( filePath.parent_path(), ec );

	Json::Value levelJson;
	if( !WriteJson( levelJson ) )
		return false;

	std::ofstream outputFile( filePath );
	if( !outputFile.is_open() )
	{
		GAIA_ERROR( "Level: failed to open {} for writing", path );
		return false;
	}

	outputFile << levelJson;
	if( !outputFile.good() )
	{
		GAIA_ERROR( "Level: failed to write {}", path );
		return false;
	}

	return true;
}

bool Level::WriteJson( Json::Value& outJson ) const
{
	if( !rtti::Serialize( *this, outJson ) )
	{
		GAIA_ERROR( "Level {}: failed to serialize level data", GetName() );
		return false;
	}

	Json::Value& entitiesJson = outJson["m_Entities"];
	if( !entitiesJson.isArray() )
	{
		GAIA_ERROR( "Level {}: missing entity list", GetName() );
		return false;
	}

	for( Json::ArrayIndex i = 0; i < entitiesJson.size(); ++i )
	{
		if( i >= m_Entities.size() || m_Entities[i] == nullptr )
			continue;

		Json::Value serializedComponents;
		if( !m_Entities[i]->SerializeComponents( serializedComponents ) )
		{
			GAIA_ERROR( "Level {}: failed to serialize the components of entity {}", GetName(), m_Entities[i]->GetName() );
			return false;
		}

		entitiesJson[i]["m_SerializedComponents"] = std::move( serializedComponents );
	}

	return true;
}

bool Level::TakeSnapshot( LevelSnapshot& outSnapshot ) const
{
	outSnapshot = LevelSnapshot();
	if( !WriteJson( outSnapshot.levelJson ) )
		return false;

	for( const unique<Entity>& entity : m_Entities )
	{
		outSnapshot.entityIds.push_back( entity->GetId() );
	}
	outSnapshot.nextEntityId = m_NextEntityId;
	return true;
}

bool Level::RestoreSnapshot( const LevelSnapshot& snapshot )
{
	ClearEntities();
	if( !ReadJson( snapshot.levelJson ) )
		return false;

	for( size_t i = 0; i < m_Entities.size(); ++i )
	{
		m_Entities[i]->m_Id = snapshot.entityIds[i];
	}
	m_NextEntityId = snapshot.nextEntityId;
	return true;
}

Entity* Level::CreateEntity( std::string_view entityName )
{
	unique<Entity> entity    = new_unique<Entity>( m_NextEntityId++, std::string( entityName ), this );
	Entity*        entityPtr = entity.get();
	m_Entities.push_back( std::move( entity ) );
	return entityPtr;
}

Entity* Level::CloneEntity( u64 id )
{
	const Entity* source = FindEntity( id );
	if( source == nullptr )
	{
		GAIA_ERROR( "Level {}: cannot clone unknown entity {}", GetName(), id );
		return nullptr;
	}

	Entity* clone = CreateEntity( MakeCloneName( source->GetName() ) );

	// Note: Set before adding the components, as they read it when they are added
	clone->SetTransform( source->GetTransform() );

	Json::Value components;
	if( !source->SerializeComponents( components ) || !clone->DeserializeComponents( components ) )
	{
		GAIA_ERROR( "Level {}: failed to clone the components of entity {}", GetName(), source->GetName() );
		RemoveEntity( clone->GetId() );
		return nullptr;
	}

	return clone;
}

std::string Level::MakeCloneName( std::string_view sourceName ) const
{
	auto isNameTaken = [this]( std::string_view name ) {
		return std::any_of( m_Entities.begin(), m_Entities.end(), [name]( const unique<Entity>& entity ) {
			return entity != nullptr && entity->GetName() == name;
		} );
	};

	const std::string baseName( RemoveCloneNumber( sourceName ) );

	// Note: Two entities can have the same name. The number only helps to tell them apart in the Hierarchy
	u64         cloneNumber = 1;
	std::string cloneName   = baseName + " (1)";
	while( isNameTaken( cloneName ) )
	{
		++cloneNumber;
		cloneName = baseName + " (" + std::to_string( cloneNumber ) + ")";
	}

	return cloneName;
}

bool Level::RemoveEntity( u64 id )
{
	for( auto it = m_Entities.begin(); it != m_Entities.end(); ++it )
	{
		if( *it != nullptr && ( *it )->GetId() == id )
		{
			// Note: Taken out of the list first, so the level doesn't find it while its components are removed
			unique<Entity> removed = std::move( *it );
			m_Entities.erase( it );
			if( m_bUpdating )
			{
				m_RemovedEntities.push_back( std::move( removed ) );
			}
			return true;
		}
	}

	return false;
}

void Level::ClearEntities()
{
	GAIA_ASSERT( !m_bUpdating );
	m_Entities.clear();
	m_ComponentFactory.Clear();
	m_PhysicsWorld.Reset();
	m_QueuedEvents.clear();
	m_NextEntityId = 1;
}

Entity* Level::FindEntity( u64 id )
{
	for( const auto& entity : m_Entities )
	{
		if( entity != nullptr && entity->GetId() == id )
			return entity.get();
	}

	return nullptr;
}

const Entity* Level::FindEntity( u64 id ) const
{
	for( const auto& entity : m_Entities )
	{
		if( entity != nullptr && entity->GetId() == id )
			return entity.get();
	}

	return nullptr;
}
