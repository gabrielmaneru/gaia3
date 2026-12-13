#pragma once

#include <math/scaledTransform.h>
#include <scene/component.h>
#include <system/eventDispatcher.h>
#include <system/rtti.h>

#include <functional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

class Level;

// Sent by an entity each time its transform is set
struct TransformChanged
{
	ScaledTransform prevTransform;
	ScaledTransform newTransform;
};

// Note: Trigger sends its events right away, so only its own components should subscribe
class Entity : public EventDispatcher
{
	RTTI_DECLARE_TYPE( Entity )
public:
	Entity() = default;
	Entity( u64 id, std::string_view entityName, Level* level );
	~Entity();

	void Update( UpdateGroup group, float deltaTime );

	Level*           GetLevel() const { return m_Level; }
	u64              GetId() const { return m_Id; }
	std::string_view GetName() const { return m_Name; }
	void             SetName( std::string_view name ) { m_Name = name; }

	ScaledTransform GetTransform() const { return m_Transform; }
	void            SetTransform( const ScaledTransform& newTransform );

	Vec3 GetPosition() const { return m_Transform.position; }
	void SetPosition( const Vec3& newPosition );

	Quat GetRotation() const { return m_Transform.rotation; }
	void SetRotation( const Quat& newRotation );

	Vec3 GetScale() const { return m_Transform.scale; }
	void SetScale( const Vec3& newScale );

	// Note: Trigger, but once the frame's physics is done. For anything another entity causes, which can have been removed
	// by then, so the event should have its id instead of a pointer
	template <typename TEvent>
	void QueueEvent( const TEvent& event );

	template <typename T, typename... Args>
	shared<T> AddComponent( Args&&... args );

	template <typename T>
	bool RemoveComponent();

	template <typename T>
	T* GetComponent();

	template <typename T>
	const T* GetComponent() const;

	bool RemoveComponent( Component* component ) { return RemoveComponentInternal( component ); }

	// Note: At most one component of each type
	Component* AddComponentByName( std::string_view typeName );
	bool       HasComponent( std::string_view typeName ) const;

	const std::vector<shared<Component>>& GetComponents() const { return m_Components; }

	bool SerializeComponents( Json::Value& outComponents ) const;
	bool DeserializeComponents( const Json::Value& inComponents );

private:
	friend class Level;

	void AttachToLevel( Level* level );
	void QueueEventInternal( std::function<void( Entity& )> sendFn );

	bool AddComponentInternal( const shared<Component>& component );
	bool RemoveComponentInternal( Component* component );
	void ClearComponents();

	u64                            m_Id = 0;
	std::string                    m_Name;
	ScaledTransform                m_Transform;
	Level*                         m_Level = nullptr;
	std::vector<shared<Component>> m_Components;
};

template <typename TEvent>
void Entity::QueueEvent( const TEvent& event )
{
	QueueEventInternal( [event]( Entity& entity ) { entity.Trigger( event ); } );
}

template <typename T, typename... Args>
shared<T> Entity::AddComponent( Args&&... args )
{
	static_assert( std::is_base_of_v<Component, T>, "T must derive from Component" );

	shared<T> component = new_shared<T>( std::forward<Args>( args )... );
	if( !AddComponentInternal( component ) )
		return nullptr;

	return component;
}

template <typename T>
bool Entity::RemoveComponent()
{
	static_assert( std::is_base_of_v<Component, T>, "T must derive from Component" );

	if( T* component = GetComponent<T>() )
		return RemoveComponentInternal( component );

	return false;
}

template <typename T>
T* Entity::GetComponent()
{
	static_assert( std::is_base_of_v<Component, T>, "T must derive from Component" );

	for( const shared<Component>& component : m_Components )
	{
		if( component == nullptr )
			continue;

		if( T* castedComponent = dynamic_cast<T*>( component.get() ) )
			return castedComponent;
	}

	return nullptr;
}

template <typename T>
const T* Entity::GetComponent() const
{
	static_assert( std::is_base_of_v<Component, T>, "T must derive from Component" );

	for( const shared<Component>& component : m_Components )
	{
		if( component == nullptr )
			continue;

		if( const T* castedComponent = dynamic_cast<const T*>( component.get() ) )
			return castedComponent;
	}

	return nullptr;
}
