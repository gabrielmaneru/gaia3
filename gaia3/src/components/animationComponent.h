#pragma once

#include <scene/componentFactory.h>

#include <string>
#include <string_view>

class ModelComponent;

// Plays a clip of the ModelComponent's model on the same entity, posing its skeleton as the game
// advances. Without a ModelComponent, or with a model nothing moves, it does nothing.
// Neither does it while the bodies of a RigidBodyComponent pose the model
class AnimationComponent : public Component
{
	RTTI_DECLARE_COMP( AnimationComponent, Component )
public:
	AnimationComponent() = default;

	void OnRemoveComponent() override;
	void OnPropertyChanged( std::string_view propertyName ) override;

	void Update( float deltaTime ) override;

	void DrawInspector() override;

	// Note: An empty name shows the model at rest
	void SetAnimation( std::string_view clipName );
	void SetLoopAnimation( bool bLoop ) { m_bLoopAnimation = bLoop; }
	void SetAnimationSpeed( float speed ) { m_AnimationSpeed = speed; }

	// Note: Seconds into the clip
	double GetAnimationTime() const { return m_AnimationTime; }

private:
	// Note: Looked up every time, a level can list the components in any order
	ModelComponent* FindModelComponent() const;
	bool            IsPosedByBodies() const;

	// Note: A negative speed plays backwards
	std::string m_Animation;
	bool        m_bLoopAnimation = true;
	float       m_AnimationSpeed = 1.0f;

	double m_AnimationTime = 0.0;
};
