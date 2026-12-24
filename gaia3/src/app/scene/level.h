#pragma once

#include <app/scene/componentFactory.h>
#include <app/scene/entity.h>
#include <core/physics/physicsWorld.h>
#include <core/system/resource.h>
#include <core/system/types.h>

#include <functional>
#include <string_view>
#include <vector>

// A copy of a level in memory. It also has the ids of the entities, which a .lvl file doesn't save
struct LevelSnapshot
{
	Json::Value      levelJson;
	std::vector<u64> entityIds;
	u64              nextEntityId = 1;
};

class Level : public Resource
{
	RTTI_DECLARE_RESOURCE( Level )
public:
	Level();
	explicit Level( std::string_view path, ResourceState state = ResourceState::NotLoaded );
	~Level();

	// Note: Updates the components, then steps the physics, and then sends the queued events
	void Update( float deltaTime );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: Only updates the components. Used while the game is stopped or paused
	void Editor_Update( float deltaTime );
	bool Editor_SaveAsInternal( std::string_view path ) override;

	bool TakeSnapshot( LevelSnapshot& outSnapshot ) const;
	bool RestoreSnapshot( const LevelSnapshot& snapshot );

	Entity* CreateEntity( std::string_view entityName );
	Entity* CloneEntity( u64 id );

	// Note: The level stops finding the entity at once. During an update it is destroyed later, as it can be the entity that is updating
	bool RemoveEntity( u64 id );
	void ClearEntities();

	Entity*       FindEntity( u64 id );
	const Entity* FindEntity( u64 id ) const;

	const std::vector<unique<Entity>>& GetEntities() const { return m_Entities; }

	// Note: See Entity::QueueEvent
	void QueueEvent( u64 entityId, std::function<void( Entity& )> sendFn );

	void                    RegisterComponent( const shared<Component>& component ) { m_ComponentFactory.RegisterComponent( component ); }
	void                    UnregisterComponent( const shared<Component>& component ) { m_ComponentFactory.UnregisterComponent( component ); }
	ComponentFactory&       GetComponentFactory() { return m_ComponentFactory; }
	const ComponentFactory& GetComponentFactory() const { return m_ComponentFactory; }

	PhysicsWorld&       GetPhysicsWorld() { return m_PhysicsWorld; }
	const PhysicsWorld& GetPhysicsWorld() const { return m_PhysicsWorld; }

	template <typename T>
	std::vector<shared<T>> GetComponents()
	{
		return m_ComponentFactory.GetComponents<T>();
	}

private:
	bool ReadJson( const Json::Value& levelJson );
	bool WriteJson( Json::Value& outJson ) const;

	struct QueuedEvent
	{
		u64                            entityId = 0;
		std::function<void( Entity& )> sendFn;
	};

	// Note: Sends the events by entity id, and the ones of an entity in the order they were queued. Events queued meanwhile wait for the next
	// call, and the ones of removed entities are dropped
	void SendQueuedEvents();

	// Note: A copy of the list, as an update can add and remove entities
	std::vector<Entity*> GetEntitiesToUpdate() const;
	bool                 IsRemoved( const Entity* entity ) const;

	std::string MakeCloneName( std::string_view sourceName ) const;

	// Note: Not saved, as the components add their actors again
	PhysicsWorld m_PhysicsWorld;

	ComponentFactory            m_ComponentFactory;
	u64                         m_NextEntityId = 1;
	std::vector<unique<Entity>> m_Entities;
	std::vector<QueuedEvent>    m_QueuedEvents;

	// Note: Removed during an update, and destroyed when it ends
	std::vector<unique<Entity>> m_RemovedEntities;
	bool                        m_bUpdating = false;
};
