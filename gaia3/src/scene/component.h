#pragma once

#include <system/eventDispatcher.h>
#include <system/rtti.h>

#include <string_view>

class Entity;

// When a component updates
enum class UpdateGroup
{
	Always, // Every frame, also while the game is stopped or paused, like the camera
	Game    // Only while the game advances
};

class Component : public EventListener
{
public:
	virtual ~Component() = default;

	virtual void OnAddComponent() {};
	virtual void OnRemoveComponent() {};

	// Note: deltaTime is the frame's seconds for UpdateGroup::Always, the game's for UpdateGroup::Game
	virtual void        Update( float deltaTime ) {};
	virtual UpdateGroup GetUpdateGroup() const { return UpdateGroup::Game; }

	// Called after the editor changes a property
	virtual void OnPropertyChanged( std::string_view propertyName ) {};

	// The default edits every RTTI property, override it to build a dedicated editing experience
	virtual void DrawInspector();

	// Forces derived components to use RTTI_DECLARE_COMP
	virtual const rtti::TypeInfo& GetTypeInfo() const = 0;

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
