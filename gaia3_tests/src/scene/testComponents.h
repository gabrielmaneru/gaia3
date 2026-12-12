#pragma once

#include <scene/componentFactory.h>
#include <scene/entity.h>

#include <vector>

class HealthComponent : public Component
{
	RTTI_DECLARE_COMP( HealthComponent, Component )
public:
	HealthComponent() = default;
	explicit HealthComponent( int health )
	    : m_Health( health )
	{
	}

	void OnAddComponent() override { ++addCount; }
	void OnRemoveComponent() override { ++removeCount; }
	void Update( float deltaTime ) override
	{
		++updateCount;
		updatedTime += deltaTime;
	}

	int   m_Health    = 100;
	int   addCount    = 0;
	int   removeCount = 0;
	int   updateCount = 0;
	float updatedTime = 0.0f;
};

// Note: Also updates while the game is stopped or paused, and hears its entity move
class ArmorComponent : public Component
{
	RTTI_DECLARE_COMP( ArmorComponent, Component )
public:
	void        OnAddComponent() override { Subscribe( GetOwner(), &ArmorComponent::OnTransformChanged ); }
	void        OnTransformChanged( const TransformChanged& event ) { moves.push_back( event ); }
	void        Update( float deltaTime ) override { ++updateCount; }
	UpdateGroup GetUpdateGroup() const override { return UpdateGroup::Always; }

	float m_Armor     = 1.5f;
	int   updateCount = 0;

	std::vector<TransformChanged> moves;
};
