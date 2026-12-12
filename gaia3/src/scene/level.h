#pragma once

#include <core/types.h>
#include <physics/physicsWorld.h>
#include <scene/componentFactory.h>
#include <scene/entity.h>
#include <system/resource.h>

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

	// Note: Physics steps with the game, once its components have updated
	void Update( UpdateGroup group, float deltaTime );

	bool LoadInternal() override;
	bool UnloadInternal() override;
	bool SaveAsInternal( std::string_view path ) override;

	bool TakeSnapshot( LevelSnapshot& outSnapshot ) const;
	bool RestoreSnapshot( const LevelSnapshot& snapshot );

	Entity* CreateEntity( std::string_view entityName );
	Entity* CloneEntity( u64 id );
	bool    RemoveEntity( u64 id );
	void    ClearEntities();

	Entity*       FindEntity( u64 id );
	const Entity* FindEntity( u64 id ) const;

	const std::vector<unique<Entity>>& GetEntities() const { return m_Entities; }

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

	std::string MakeCloneName( std::string_view sourceName ) const;

	// Note: Not saved, the components add their bodies
	PhysicsWorld m_PhysicsWorld;

	ComponentFactory            m_ComponentFactory;
	u64                         m_NextEntityId = 1;
	std::vector<unique<Entity>> m_Entities;
};
