#pragma once

#include <app/scene/componentFactory.h>
#include <core/model/skeleton.h>

#include <string>
#include <string_view>
#include <utility>

class ModelComponent;

// Plays a clip of the ModelComponent's model on the same entity, giving the entity a pose for its skeleton as the game
// advances. Without a ModelComponent, or with a model nothing moves, it does nothing.
// While the bodies of a PhysicsComponent move the bones it goes on, but its poses aren't shown
class AnimationComponent : public Component
{
	RTTI_DECLARE_COMP( AnimationComponent, Component )
public:
	AnimationComponent() = default;

	void OnAddComponent() override;
	void OnRemoveComponent() override;

	void Update( float deltaTime ) override;

	void Editor_OnPropertyChanged( std::string_view propertyName ) override;
	void Editor_DrawInspector() override;

	// Note: An empty name shows the model at rest
	void SetAnimation( std::string_view clipName );
	void SetLoopAnimation( bool bLoop ) { m_bLoopAnimation = bLoop; }
	void SetAnimationSpeed( float speed ) { m_AnimationSpeed = speed; }

	// Note: Seconds into the clip
	double GetAnimationTime() const { return m_AnimationTime; }

	// Note: How it wants the bones this frame. With an actor it is the one that decides
	void SetPose( const SkeletonPose& pose );

	// Note: For its entity, which only leaves it the skeleton while there is no actor
	const Skeleton*  GetSkeleton() const { return m_Skeleton.get(); }
	void             SetSkeleton( unique<Skeleton> skeleton ) { m_Skeleton = std::move( skeleton ); }
	unique<Skeleton> TakeSkeleton() { return std::move( m_Skeleton ); }

private:
	// Note: Looked up every time, a level can list the components in any order
	ModelComponent* FindModelComponent() const;

	// Note: A negative speed plays backwards
	std::string m_Animation;
	bool        m_bLoopAnimation = true;
	float       m_AnimationSpeed = 1.0f;

	double m_AnimationTime = 0.0;

	unique<Skeleton> m_Skeleton;
};
