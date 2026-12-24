#pragma once

#include <app/scene/componentFactory.h>
#include <core/animation/crossfade.h>
#include <core/model/skeleton.h>

#include <string>
#include <string_view>
#include <utility>

class Model;
class ModelComponent;

// Plays a clip, or a blend space of several, of the model that the entity's ModelComponent has, and poses the entity's skeleton with it. Without a ModelComponent, or with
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

	// Note: Starts the clip while the last one fades out. Without fadeSeconds it takes the ones of the component, and with 0 it jumps. An empty
	// name shows the rest pose
	void SetAnimation( std::string_view clipName );
	void SetAnimation( std::string_view clipName, float fadeSeconds );
	void SetFadeSeconds( float seconds ) { m_FadeSeconds = seconds; }

	// Note: Plays the clips of the space, mixed by the value, until SetAnimation. It fades like a clip. The space isn't saved, so a level that is
	// loaded starts with its clip
	void SetBlendSpace( const BlendSpace& space );
	void SetBlendSpace( const BlendSpace& space, float fadeSeconds );

	// Note: The speed of the entity, in m/s. It can be set before the space, and is kept while a clip plays
	void SetBlendValue( float value );

	// Note: For the clip that was set last. The ones that fade out keep what they had
	void SetLoopAnimation( bool bLoop ) { m_bLoopAnimation = bLoop; }
	void SetAnimationSpeed( float speed ) { m_AnimationSpeed = speed; }

	// Note: The seconds since the start of the clip
	double GetAnimationTime() const { return m_Crossfade.GetTime(); }

	// Note: Shows that moment at once, also in a fade or while the game is paused. Outside the clip, a loop goes around and
	// the others stay at the nearest end. Without a clip, or with a blend space, there is no time to set
	void SetAnimationTime( double seconds );

	// Note: The clips that are playing now
	const Crossfade& GetCrossfade() const { return m_Crossfade; }

	// Note: Sets the pose that the animation wants this frame. With an actor, the actor decides which bones use it
	void SetPose( const SkeletonPose& pose );

	// Note: Only for the entity, which gives the skeleton to this component when there is no actor
	const Skeleton*  GetSkeleton() const { return m_Skeleton.get(); }
	void             SetSkeleton( unique<Skeleton> skeleton ) { m_Skeleton = std::move( skeleton ); }
	unique<Skeleton> TakeSkeleton() { return std::move( m_Skeleton ); }

private:
	// Note: Looked up each time, as a level can have its components in any order
	ModelComponent* FindModelComponent() const;

	// Note: Null without a model, or with one that has no bones
	const Model* FindModelWithBones() const;

	// Note: Gives the crossfade the clip and settings below, which a level or the inspector can change directly
	void UpdateCrossfade();
	void ShowCrossfade( const Model& model );

	// Note: A negative speed plays backwards
	std::string m_Animation;
	bool        m_bLoopAnimation = true;
	float       m_AnimationSpeed = 1.0f;
	float       m_FadeSeconds    = 0.0f;

	float     m_BlendValue = 0.0f;
	Crossfade m_Crossfade;

	unique<Skeleton> m_Skeleton;
};
