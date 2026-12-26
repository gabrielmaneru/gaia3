#pragma once

#include <app/scene/componentFactory.h>
#include <core/animation/animLayer.h>
#include <core/animation/animStateMachinePlayer.h>
#include <core/animation/clipDictionary.h>
#include <core/animation/crossfade.h>
#include <core/model/skeleton.h>
#include <core/system/resourceRef.h>

#include <string>
#include <string_view>
#include <utility>

class Model;
class ModelComponent;

// Plays a clip, a blend space of several or a state machine, with the clips of a .clips, and poses the entity's skeleton with it. The model of the
// ModelComponent needs the same .skel as the clips, or it stays at rest. Without a ModelComponent, or with a model that nothing moves, it does
// nothing. While the bodies of a PhysicsComponent move the bones, the clip still advances but isn't shown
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

	// Note: The clips that all the rest plays. What plays goes on with the new ones, except a state machine, which starts again. An empty name
	// removes them
	void SetClips( std::string_view name );

	// Note: For a dictionary made in code, which is already linked. Only its name is saved
	void SetClips( const shared<ClipDictionary>& clips );

	// Note: Empty without a dictionary
	const AnimationLibrary& GetLibrary() const;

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

	// Note: While it has one, it plays that instead of the clip or the blend space. It starts from its first state. An empty name removes it
	void SetStateMachine( std::string_view name );

	// Note: What the game tells the state machine. They aren't saved, so a level that is loaded starts with the ones of the file. These return
	// false when it doesn't have that name, or it isn't of that type. A trigger only lasts until the next update
	bool SetParameter( std::string_view name, float value ) { return m_StatePlayer.SetParameter( name, value ); }
	bool SetParameter( std::string_view name, bool bValue ) { return m_StatePlayer.SetParameter( name, bValue ); }
	bool SetTrigger( std::string_view name ) { return m_StatePlayer.SetTrigger( name ); }

	// Note: Has no state without a state machine
	const AnimStateMachinePlayer& GetStatePlayer() const { return m_StatePlayer; }

	// Note: Plays a clip on that bone and everything under it, over what plays below, which can change meanwhile. A clip that doesn't loop
	// ends by itself. The layer isn't saved. It needs the model, so without one it does nothing
	void PlayLayer( std::string_view clipName, std::string_view boneName, bool bLoop, float fadeSeconds );
	void StopLayer( float fadeSeconds );

	const AnimLayer& GetLayer() const { return m_Layer; }

	// Note: For the clip that was set last. The ones that fade out keep what they had
	void SetLoopAnimation( bool bLoop ) { m_bLoopAnimation = bLoop; }
	void SetAnimationSpeed( float speed ) { m_AnimationSpeed = speed; }

	// Note: The seconds since the start of the clip
	double GetAnimationTime() const { return m_Crossfade.GetTime(); }

	// Note: Shows that moment at once, also in a fade or while the game is paused. Outside the clip, a loop goes around and
	// the others stay at the nearest end. Without a clip, or with a blend space or a state machine, there
	// is no time to set. The layer stays as it is
	void SetAnimationTime( double seconds );

	// Note: The clips that are playing now, without a state machine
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

	// Note: Whether both have the same .skel
	bool FitsModel( const Model& model ) const;

	void ResolveClips();

	bool HasStateMachine() const { return m_StatePlayer.GetState() != nullptr; }
	void ResolveStateMachine();
	void StartStateMachine();

	// Note: Warns once for each model, when the clips can't move it
	void CheckModel( const Model& model );

	// Note: Warns once about what the state machine looks for and the dictionary doesn't have: clips, their speeds and their marks
	void CheckStateClips();
	void CheckStateClip( u32 stateIndex, const std::string& clipName ) const;

	void Editor_DrawStateMachine();

	// Note: Gives the crossfade the clip and settings below, which a level or the inspector can change directly
	void UpdateCrossfade();

	// Note: The state machine or the crossfade, with the layer over it
	void ShowPose( const Model& model );

	ResourceRef<ClipDictionary> m_Clips;
	const Model*                m_CheckedModel = nullptr;

	// Note: A negative speed plays backwards
	std::string m_Animation;
	bool        m_bLoopAnimation = true;
	float       m_AnimationSpeed = 1.0f;
	float       m_FadeSeconds    = 0.0f;

	float     m_BlendValue = 0.0f;
	Crossfade m_Crossfade;

	ResourceRef<AnimStateMachine> m_StateMachine;
	AnimStateMachinePlayer        m_StatePlayer;
	bool                          m_bCheckedStates = false;

	AnimLayer m_Layer;

	unique<Skeleton> m_Skeleton;
};
