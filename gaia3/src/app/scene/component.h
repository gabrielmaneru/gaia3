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

	// Note: Each frame that the game advances, with its seconds
	virtual void Update( float deltaTime ) {};

	// Note: The ones with Editor_ are only for the editor, a game never needs them.
	// Each frame that the game doesn't advance, as it is stopped or paused, with the frame's seconds
	virtual void Editor_Update( float deltaTime ) {};

	// Called after the editor changes a property
	virtual void Editor_OnPropertyChanged( std::string_view propertyName ) {};

	// The default edits every RTTI property, override it to build a dedicated editing experience
	virtual void Editor_DrawInspector();

	// Forces derived components to use RTTI_DECLARE_COMP
	virtual const rtti::TypeInfo& GetTypeInfo() const = 0;

	// Note: The type right below Component, however many derive from it. An entity has at most one component of each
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

// Note: Also when it is of a type derived from it, so it can be cast to it
template <typename T>
bool IsComponentOf( const Component& component )
{
	static_assert( std::is_base_of_v<Component, T>, "T must derive from Component" );

	// Note: Without its own it would have its base's type, and others would be taken for it
	static_assert( std::is_same_v<typename T::DeclaredType, T>, "T must use RTTI_DECLARE_COMP or RTTI_DECLARE_DERIVED" );
	return component.GetTypeInfo().IsA( T::StaticTypeInfo() );
}
