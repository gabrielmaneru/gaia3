#pragma once

#include <animation/skeleton.h>
#include <math/scaledTransform.h>
#include <physics/physicsEntity.h>
#include <scene/component.h>
#include <system/eventDispatcher.h>
#include <system/rtti.h>

#include <functional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

class Collider;
class Level;

// Sent by an entity each time its transform is set
struct TransformChanged
{
	ScaledTransform prevTransform;
	ScaledTransform newTransform;
};

// Sent by both entities of two colliders whose response is Detect, once the physics has stepped, with the id of the
// other one. Those that are pushed apart send nothing
struct CollisionStarted
{
	u64 entityId = 0;

	// Note: Which body of each, always 0 for one with a single body
	u32 ownBody   = 0;
	u32 otherBody = 0;
};

// Note: Also when the other entity or its PhysicsComponent is removed, so the id may not find anything
struct CollisionEnded
{
	u64 entityId  = 0;
	u32 ownBody   = 0;
	u32 otherBody = 0;
};

// Note: Trigger sends its events right away, so only its own components should subscribe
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

	// Note: What it is in physics, null without a PhysicsComponent, which sets it. The PhysicsWorld owns it
	PhysicsActor* GetActor() const { return m_Actor; }
	void          SetActor( PhysicsActor* actor );

	// Note: The only one it has, null when nothing moves its bones, and its model is then drawn at rest. Its actor owns it, or its
	// AnimationComponent without an actor
	const Skeleton* GetSkeleton() const;

	// Note: Moves the skeleton to who has to own it now, in its pose, or makes or destroys it. Call it after changing the bones of the
	// model, the animation, or whether the bodies of the actor move bones
	void AssignSkeleton();

	// Note: Of a collider that a query found, null when it is of none
	static Entity* FromCollider( const Collider* collider );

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

	bool HasComponent( std::string_view typeName ) const;

	const std::vector<shared<Component>>& GetComponents() const { return m_Components; }

	bool SerializeComponents( Json::Value& outComponents ) const;
	bool DeserializeComponents( const Json::Value& inComponents );

	void Editor_Update( float deltaTime );

	// Note: At most one component of each type, and of those that share a base, see Component::GetBaseTypeInfo
	Component* Editor_AddComponentByName( std::string_view typeName );
	bool       Editor_CanAddComponent( std::string_view typeName ) const;

private:
	friend class Level;

	void SetPoseFromPhysics( const RigidTransform& pose ) override;
	void OnCollisionStarted( u32 body, PhysicsActor& other, u32 otherBody ) override;
	void OnCollisionEnded( u32 body, PhysicsActor& other, u32 otherBody ) override;

	// Note: Without moving its actor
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
