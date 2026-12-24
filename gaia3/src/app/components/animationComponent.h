#pragma once

#include <app/scene/componentFactory.h>
#include <core/model/skeleton.h>

#include <string>
#include <string_view>
#include <utility>

class ModelComponent;

// Plays a clip of the model that the entity's ModelComponent has, and poses the entity's skeleton with it. Without a ModelComponent, or with
// a model that nothing moves, it does nothing. While the bodies of a PhysicsComponent move the bones, the clip still advances but isn't
// shown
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

	// Note: An empty name shows the rest pose
	void SetAnimation( std::string_view clipName );
	void SetLoopAnimation( bool bLoop ) { m_bLoopAnimation = bLoop; }
	void SetAnimationSpeed( float speed ) { m_AnimationSpeed = speed; }

	// Note: The seconds since the start of the clip
	double GetAnimationTime() const { return m_AnimationTime; }

	// Note: Shows that moment at once, also while the game is paused. Outside the clip, a loop goes around and the others stay at the nearest end.
	// Without a clip it does nothing
	void SetAnimationTime( double seconds );

	// Note: Sets the pose that the animation wants this frame. With an actor, the actor decides which bones use it
	void SetPose( const SkeletonPose& pose );

	// Note: Only for the entity, which gives the skeleton to this component when there is no actor
	const Skeleton*  GetSkeleton() const { return m_Skeleton.get(); }
	void             SetSkeleton( unique<Skeleton> skeleton ) { m_Skeleton = std::move( skeleton ); }
	unique<Skeleton> TakeSkeleton() { return std::move( m_Skeleton ); }

private:
	// Note: Looked up each time, as a level can have its components in any order
	ModelComponent* FindModelComponent() const;

	// Note: A negative speed plays backwards
	std::string m_Animation;
	bool        m_bLoopAnimation = true;
	float       m_AnimationSpeed = 1.0f;

	double m_AnimationTime = 0.0;

	unique<Skeleton> m_Skeleton;
};
