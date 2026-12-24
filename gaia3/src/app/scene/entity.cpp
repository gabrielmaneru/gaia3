#include "entity.h"

#include <app/components/animationComponent.h>
#include <app/components/modelComponent.h>
#include <app/scene/component.h>
#include <app/scene/componentFactory.h>
#include <app/scene/level.h>
#include <core/gfx/model.h>
#include <core/physics/physicsActor.h>
#include <core/system/log.h>

#include <algorithm>
#include <utility>

RTTI_DEFINE_TYPE( Entity,
                  RTTI_PROPERTY( m_Name ),
                  RTTI_PROPERTY( m_Transform ) )

Entity::Entity( u64 id, std::string_view entityName, Level* level )
    : m_Id( id ), m_Name( entityName ), m_Transform( ScaledTransform::V_Identity )
{
	AttachToLevel( level );
}

Entity::~Entity()
{
	ClearComponents();
}

void Entity::Update( float deltaTime )
{
	// Note: Goes by index and holds each component, as a component can add others or remove itself
	for( size_t i = 0; i < m_Components.size(); ++i )
	{
		const shared<Component> component = m_Components[i];
		component->Update( deltaTime );
	}
}

void Entity::SetTransform( const ScaledTransform& newTransform )
{
	if( m_Actor != nullptr )
	{
		m_Actor->SetInterpolatedPose( RigidTransform( newTransform ) );
	}
	ChangeTransform( newTransform );
}

void Entity::SetPoseFromPhysics( const RigidTransform& pose )
{
	ChangeTransform( ScaledTransform( pose, m_Transform.scale ) );
}

void Entity::ChangeTransform( const ScaledTransform& newTransform )
{
	const TransformChanged event{ m_Transform, newTransform };
	m_Transform = newTransform;
	Trigger( event );
}

void Entity::SetPosition( const Vec3& newPosition )
{
	SetTransform( ScaledTransform( newPosition, m_Transform.rotation, m_Transform.scale ) );
}

void Entity::SetRotation( const Quat& newRotation )
{
	SetTransform( ScaledTransform( m_Transform.position, newRotation, m_Transform.scale ) );
}

void Entity::SetScale( const Vec3& newScale )
{
	SetTransform( ScaledTransform( m_Transform.position, m_Transform.rotation, newScale ) );
}

Entity* Entity::FromActor( const PhysicsActor* actor )
{
	return actor != nullptr ? static_cast<Entity*>( actor->GetEntity() ) : nullptr;
}

void Entity::SetActor( PhysicsActor* actor )
{
	unique<Skeleton> skeleton = TakeSkeleton();
	m_Actor                   = actor;
	GiveSkeleton( std::move( skeleton ) );
}

const Skeleton* Entity::GetSkeleton() const
{
	if( m_Actor != nullptr )
		return m_Actor->GetSkeleton();

	const AnimationComponent* animation = GetComponent<AnimationComponent>();
	return animation != nullptr ? animation->GetSkeleton() : nullptr;
}

void Entity::AssignSkeleton()
{
	GiveSkeleton( TakeSkeleton() );
}

unique<Skeleton> Entity::TakeSkeleton()
{
	if( m_Actor != nullptr )
		return m_Actor->TakeSkeleton();

	AnimationComponent* animation = GetComponent<AnimationComponent>();
	return animation != nullptr ? animation->TakeSkeleton() : nullptr;
}

void Entity::GiveSkeleton( unique<Skeleton> skeleton )
{
	AnimationComponent*   animation      = GetComponent<AnimationComponent>();
	const ModelComponent* modelComponent = GetComponent<ModelComponent>();
	const Model*          model          = modelComponent != nullptr ? modelComponent->GetModel() : nullptr;
	const SkeletonData*   data           = model != nullptr ? &model->GetSkeletonData() : nullptr;
	const bool            bMovedByBodies = m_Actor != nullptr && m_Actor->MovesBones();
	if( data == nullptr || data->IsEmpty() || ( animation == nullptr && !bMovedByBodies ) )
		return;

	if( skeleton == nullptr )
	{
		skeleton = new_unique<Skeleton>();
	}
	if( skeleton->GetData() != data )
	{
		skeleton->SetData( *data );

		// Note: The pose of this frame is for the old bones
		if( m_Actor != nullptr )
		{
			m_Actor->SetAnimationPose( SkeletonPose() );
		}
	}

	if( m_Actor != nullptr )
	{
		m_Actor->SetSkeleton( std::move( skeleton ) );
	}
	else
	{
		animation->SetSkeleton( std::move( skeleton ) );
	}
}

void Entity::OnCollisionStarted( PhysicsActor& other )
{
	const Entity* entity = FromActor( &other );
	if( entity != nullptr )
	{
		QueueEvent( CollisionStarted{ entity->GetId() } );
	}
}

void Entity::OnCollisionEnded( PhysicsActor& other )
{
	const Entity* entity = FromActor( &other );
	if( entity != nullptr )
	{
		QueueEvent( CollisionEnded{ entity->GetId() } );
	}
}

bool Entity::HasComponent( std::string_view typeName ) const
{
	return std::any_of( m_Components.begin(), m_Components.end(), [typeName]( const shared<Component>& component ) {
		return component != nullptr && typeName == component->GetTypeInfo().Name;
	} );
}

bool Entity::SerializeComponents( Json::Value& outComponents ) const
{
	outComponents = Json::Value( Json::arrayValue );

	for( const shared<Component>& component : m_Components )
	{
		if( component == nullptr )
			continue;

		Json::Value componentJson;
		if( !rtti::SerializeObject( component.get(), component->GetTypeInfo(), componentJson ) )
			return false;

		Json::Value serializedComponent( Json::objectValue );
		serializedComponent["m_TypeName"] = component->GetTypeInfo().Name;
		serializedComponent["m_Data"]     = std::move( componentJson );
		outComponents.append( std::move( serializedComponent ) );
	}

	return true;
}

bool Entity::DeserializeComponents( const Json::Value& inComponents )
{
	if( !inComponents.isArray() )
	{
		GAIA_ERROR( "Entity {}: component list is not an array", m_Name );
		return false;
	}

	bool allComponentsRestored = true;
	ClearComponents();

	for( const Json::Value& serializedComponent : inComponents )
	{
		if( !serializedComponent.isObject() )
		{
			GAIA_ERROR( "Entity {}: component entry is not an object", m_Name );
			allComponentsRestored = false;
			continue;
		}

		const Json::Value& componentTypeJson = serializedComponent["m_TypeName"];
		const Json::Value& componentDataJson = serializedComponent["m_Data"];
		if( !componentTypeJson.isString() || !componentDataJson.isObject() )
		{
			GAIA_ERROR( "Entity {}: component entry has no valid type or data", m_Name );
			allComponentsRestored = false;
			continue;
		}

		shared<Component> component = MakeComponent( componentTypeJson.asString() );
		if( component == nullptr )
		{
			GAIA_ERROR( "Entity {}: unknown component type {}", m_Name, componentTypeJson.asString() );
			allComponentsRestored = false;
			continue;
		}

		if( HasSameBase( *component ) )
		{
			GAIA_WARN( "Entity {}: ignoring a duplicate {}, keeping the first one", m_Name, componentTypeJson.asString() );
			continue;
		}

		if( !rtti::DeserializeObject( component.get(), component->GetTypeInfo(), componentDataJson ) )
		{
			GAIA_ERROR( "Entity {}: invalid data for component {}", m_Name, componentTypeJson.asString() );
			allComponentsRestored = false;
			continue;
		}

		if( !AddComponentInternal( component ) )
		{
			GAIA_ERROR( "Entity {}: failed to add component {}", m_Name, componentTypeJson.asString() );
			allComponentsRestored = false;
			continue;
		}
	}

	return allComponentsRestored;
}

void Entity::Editor_Update( float deltaTime )
{
	// Note: Goes by index and holds each component, as a component can add others or remove itself
	for( size_t i = 0; i < m_Components.size(); ++i )
	{
		const shared<Component> component = m_Components[i];
		component->Editor_Update( deltaTime );
	}
}

Component* Entity::Editor_AddComponentByName( std::string_view typeName )
{
	shared<Component> component = MakeComponent( typeName );
	if( component == nullptr || !AddComponentInternal( component ) )
	{
		GAIA_ERROR( "Entity {}: failed to add component {}", m_Name, typeName );
		return nullptr;
	}

	return component.get();
}

bool Entity::Editor_CanAddComponent( std::string_view typeName ) const
{
	const shared<Component> component = MakeComponent( typeName );
	return component != nullptr && !HasSameBase( *component );
}

void Entity::AttachToLevel( Level* level )
{
	GAIA_ASSERT( level != nullptr );
	GAIA_ASSERT( m_Level == nullptr );
	m_Level = level;
}

void Entity::QueueEventInternal( std::function<void( Entity& )> sendFn )
{
	m_Level->QueueEvent( m_Id, std::move( sendFn ) );
}

shared<Component> Entity::MakeComponent( std::string_view typeName ) const
{
	return m_Level != nullptr ? m_Level->GetComponentFactory().Create( typeName ) : nullptr;
}

bool Entity::HasSameBase( const Component& component ) const
{
	for( const shared<Component>& other : m_Components )
	{
		if( other != nullptr && other->GetBaseTypeInfo().TypeId == component.GetBaseTypeInfo().TypeId )
			return true;
	}
	return false;
}

bool Entity::AddComponentInternal( const shared<Component>& component )
{
	if( component == nullptr || component->HasOwner() )
		return false;

	if( HasSameBase( *component ) )
	{
		GAIA_ERROR( "Entity {}: already has a {}", m_Name, component->GetBaseTypeInfo().Name );
		return false;
	}

	m_Components.push_back( component );
	component->SetOwner( this );
	component->OnAddComponent();

	if( m_Level != nullptr )
		m_Level->RegisterComponent( component );

	return true;
}

bool Entity::RemoveComponentInternal( Component* component )
{
	auto it = std::find_if( m_Components.begin(),
	                        m_Components.end(),
	                        [component]( const shared<Component>& current ) { return current.get() == component; } );
	if( it == m_Components.end() )
		return false;

	shared<Component> componentToRemove = *it;

	// Note: Taken out of the list first, so the entity doesn't find it while OnRemoveComponent runs
	m_Components.erase( it );

	if( m_Level != nullptr )
		m_Level->UnregisterComponent( componentToRemove );

	componentToRemove->OnRemoveComponent();
	componentToRemove->UnsubscribeAll();
	componentToRemove->SetOwner( nullptr );
	return true;
}

void Entity::ClearComponents()
{
	while( !m_Components.empty() )
	{
		RemoveComponentInternal( m_Components.front().get() );
	}
}
