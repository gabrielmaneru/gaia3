#pragma once

#include <app/scene/componentFactory.h>
#include <app/scene/entity.h>
#include <core/physics/physicsWorld.h>
#include <core/system/resource.h>
#include <core/system/types.h>

#include <functional>
#include <string_view>
#include <vector>

// A level kept in memory, with the entity ids a .lvl doesn't save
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

	// Note: Physics steps with the game, once its components have updated. Then the queued events are sent
	void Update( float deltaTime );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: While the game is stopped or paused, only the components
	void Editor_Update( float deltaTime );
	bool Editor_SaveAsInternal( std::string_view path ) override;

	bool TakeSnapshot( LevelSnapshot& outSnapshot ) const;
	bool RestoreSnapshot( const LevelSnapshot& snapshot );

	Entity* CreateEntity( std::string_view entityName );
	Entity* CloneEntity( u64 id );

	// Note: At once for whoever looks for it. In the middle of an update it is destroyed a bit later, as it can be the one updating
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

	// Note: By entity id, and those of an entity in the order they were queued. One queued meanwhile waits for the next
	// time, and those of a removed entity are dropped
	void SendQueuedEvents();

	// Note: Those that exist now, as an update can add and remove others
	std::vector<Entity*> GetEntitiesToUpdate() const;
	bool                 IsRemoved( const Entity* entity ) const;

	std::string MakeCloneName( std::string_view sourceName ) const;

	// Note: Not saved, the components add their bodies
	PhysicsWorld m_PhysicsWorld;

	ComponentFactory            m_ComponentFactory;
	u64                         m_NextEntityId = 1;
	std::vector<unique<Entity>> m_Entities;
	std::vector<QueuedEvent>    m_QueuedEvents;

	// Note: They wait here for the update to end
	std::vector<unique<Entity>> m_RemovedEntities;
	bool                        m_bUpdating = false;
};
