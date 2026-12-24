#pragma once

#include <app/scene/component.h>
#include <core/math/scaledTransform.h>
#include <core/model/skeleton.h>
#include <core/physics/physicsEntity.h>
#include <core/system/eventDispatcher.h>
#include <core/system/rtti.h>

#include <functional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

class Level;

// An entity sends it each time its transform is set
struct TransformChanged
{
	ScaledTransform prevTransform;
	ScaledTransform newTransform;
};

// Both entities send it when two colliders whose response is Detect start to touch, with the id of the other entity. It is sent after the
// physics steps of the frame. Colliders that push each other apart don't send it
struct CollisionStarted
{
	u64 entityId = 0;
};

// Note: Also sent when the other entity or its PhysicsComponent is removed, so the id may not find any entity
struct CollisionEnded
{
	u64 entityId = 0;
};

// Note: Trigger sends an event at once, so only the entity's own components should subscribe to it
class Entity : public EventDispatcher, public PhysicsEntity
{
	RTTI_DECLARE_TYPE( Entity )
public:
	Entity() = default;
	Entity( u64 id, std::string_view entityName, Level* level );
	~Entity();

	void Update( float deltaTime );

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

	// Note: The entity's actor in the PhysicsWorld, which owns it. The PhysicsComponent sets it, and without one it is null
	PhysicsActor* GetActor() const { return m_Actor; }
	void          SetActor( PhysicsActor* actor );

	// Note: The entity has at most one skeleton. It is null when nothing moves the bones, and then the model is drawn in its rest pose. The actor
	// owns the skeleton, or the AnimationComponent when there is no actor
	const Skeleton* GetSkeleton() const;

	// Note: Creates or destroys the skeleton, or moves it to its new owner keeping the pose. Call it after changing the model's bones, the
	// animation, or whether the bodies of the actor move bones
	void AssignSkeleton();

	// Note: The entity of an actor that a query found, or null when the actor has none. Only entities derive from PhysicsEntity
	static Entity* FromActor( const PhysicsActor* actor );

	// Note: Like Trigger, but sent after the physics of the frame. Use it for events that another entity causes. That entity can be gone by
	// then, so the event should have its id and not a pointer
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

	bool HasComponent( std::string_view typeName ) const;

	const std::vector<shared<Component>>& GetComponents() const { return m_Components; }

	bool SerializeComponents( Json::Value& outComponents ) const;
	bool DeserializeComponents( const Json::Value& inComponents );

	void Editor_Update( float deltaTime );

	// Note: Does nothing when the entity already has a component with the same base type, see Component::GetBaseTypeInfo
	Component* Editor_AddComponentByName( std::string_view typeName );
	bool       Editor_CanAddComponent( std::string_view typeName ) const;

private:
	friend class Level;

	void SetPoseFromPhysics( const RigidTransform& pose ) override;
	void OnCollisionStarted( PhysicsActor& other ) override;
	void OnCollisionEnded( PhysicsActor& other ) override;

	// Note: Doesn't move the actor
	void ChangeTransform( const ScaledTransform& newTransform );

	unique<Skeleton> TakeSkeleton();
	void             GiveSkeleton( unique<Skeleton> skeleton );

	void AttachToLevel( Level* level );
	void QueueEventInternal( std::function<void( Entity& )> sendFn );

	shared<Component> MakeComponent( std::string_view typeName ) const;
	bool              HasSameBase( const Component& component ) const;

	bool AddComponentInternal( const shared<Component>& component );
	bool RemoveComponentInternal( Component* component );
	void ClearComponents();

	u64                            m_Id = 0;
	std::string                    m_Name;
	ScaledTransform                m_Transform;
	Level*                         m_Level = nullptr;
	PhysicsActor*                  m_Actor = nullptr;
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
		if( component != nullptr && IsComponentOf<T>( *component ) )
			return static_cast<T*>( component.get() );
	}

	return nullptr;
}

template <typename T>
const T* Entity::GetComponent() const
{
	static_assert( std::is_base_of_v<Component, T>, "T must derive from Component" );

	for( const shared<Component>& component : m_Components )
	{
		if( component != nullptr && IsComponentOf<T>( *component ) )
			return static_cast<const T*>( component.get() );
	}

	return nullptr;
}
