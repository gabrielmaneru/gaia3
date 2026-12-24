#pragma once

#include <core/system/eventDispatcher.h>
#include <core/system/rtti.h>

#include <string_view>
#include <type_traits>

class Entity;

class Component : public EventListener
{
public:
	virtual ~Component() = default;

	virtual void OnAddComponent() {};
	virtual void OnRemoveComponent() {};

	// Called every frame while the game plays. deltaTime is in seconds
	virtual void Update( float deltaTime ) {};

	// Note: The functions with Editor_ are only for the editor, and a game never needs them
	// Called every frame while the game is stopped or paused. deltaTime is in seconds
	virtual void Editor_Update( float deltaTime ) {};

	// Called after the editor changes a property
	virtual void Editor_OnPropertyChanged( std::string_view propertyName ) {};

	// Draws the component in the inspector. By default it has a widget for each RTTI property
	virtual void Editor_DrawInspector();

	// Declared by RTTI_DECLARE_COMP, which every component has to use
	virtual const rtti::TypeInfo& GetTypeInfo() const = 0;

	// Note: The type that derives directly from Component, however many types are between it and this one. An entity has at most one component
	// of each base type
	virtual const rtti::TypeInfo& GetBaseTypeInfo() const = 0;

	Entity* GetOwner() const { return m_Owner; }
	bool    HasOwner() const { return m_Owner != nullptr; }

protected:
	// Note: Only derived component types can be created
	Component() = default;

private:
	friend class Entity;
	void SetOwner( Entity* owner ) { m_Owner = owner; }

	Entity* m_Owner = nullptr;
};

// Note: Also true for a component of a type that derives from T, so it can be cast to T
template <typename T>
bool IsComponentOf( const Component& component )
{
	static_assert( std::is_base_of_v<Component, T>, "T must derive from Component" );

	// Note: Without its own macro, T would have the type of its base, and other components would be taken for a T
	static_assert( std::is_same_v<typename T::DeclaredType, T>, "T must use RTTI_DECLARE_COMP or RTTI_DECLARE_DERIVED" );
	return component.GetTypeInfo().IsA( T::StaticTypeInfo() );
}
