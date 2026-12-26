#include "animationComponent.h"

#include <app/app.h>
#include <app/components/modelComponent.h>
#include <app/editor/inspector.h>
#include <app/scene/entity.h>
#include <core/gfx/model.h>
#include <core/math/mathHelpers.h>
#include <core/physics/physicsActor.h>
#include <core/system/log.h>
#include <core/system/type_id.h>
#include <core/utils/containers.h>

#include <format>
#include <string>
#include <vector>

RTTI_DEFINE_COMP( AnimationComponent,
                  RTTI_PROPERTY( m_Clips ),
                  RTTI_PROPERTY( m_Animation ),
                  RTTI_PROPERTY( m_bLoopAnimation ),
                  RTTI_PROPERTY( m_AnimationSpeed ),
                  RTTI_PROPERTY( m_FadeSeconds ),
                  RTTI_PROPERTY( m_StateMachine ) )

void AnimationComponent::OnAddComponent()
{
	ResolveClips();
	ResolveStateMachine();
	GetOwner()->AssignSkeleton();
}

void AnimationComponent::OnRemoveComponent()
{
	m_Skeleton.reset();
	m_StatePlayer = AnimStateMachinePlayer();
	m_StateMachine.Release();
	m_Clips.Release();
	GetOwner()->AssignSkeleton();
}

void AnimationComponent::Update( float deltaTime )
{
	const Model* model = FindModelWithBones();
	if( model == nullptr )
		return;

	CheckModel( *model );
	if( HasStateMachine() )
	{
		CheckStateClips();
		m_StatePlayer.Advance( deltaTime );
	}
	else
	{
		UpdateCrossfade();
		m_Crossfade.Advance( deltaTime, GetLibrary() );
	}
	m_Layer.Advance( deltaTime, GetLibrary(), model->GetSkeletonData() );
	ShowPose( *model );
}

void AnimationComponent::Editor_OnPropertyChanged( std::string_view propertyName )
{
	if( propertyName == "m_Clips" )
	{
		ResolveClips();
	}
	if( propertyName == "m_Animation" )
	{
		m_Crossfade.Play( m_Animation, 0.0f );
	}
	if( propertyName == "m_StateMachine" )
	{
		ResolveStateMachine();
	}
}

void AnimationComponent::Editor_DrawInspector()
{
	const ModelComponent* modelComponent = FindModelComponent();
	const Model*          model          = modelComponent != nullptr ? modelComponent->GetModel() : nullptr;
	if( modelComponent == nullptr )
	{
		Inspector::ShowNote( "Moves the model of a ModelComponent on this entity, add one to animate" );
	}
	else if( m_Clips.GetPointer() == nullptr )
	{
		Inspector::ShowNote( "Choose its clips to play them" );
	}
	else if( model != nullptr && !FitsModel( *model ) )
	{
		Inspector::ShowNote( "The clips are for another skeleton, so they can't move this model" );
	}
	const PhysicsActor* actor = HasOwner() ? GetOwner()->GetActor() : nullptr;
	if( actor != nullptr && actor->MovesBones() )
	{
		Inspector::ShowNote( "The bodies of the PhysicsComponent move the bones, so the clip plays without being seen" );
	}

	if( m_Crossfade.GetBlendPlayer() != nullptr && !HasStateMachine() )
	{
		Inspector::ShowNote( "It plays a blend space now. Choosing an animation plays that one instead" );
	}

	if( m_Layer.IsPlaying() )
	{
		Inspector::ShowNote( std::format( "A layer plays {} from the bone {}, over the animation", m_Layer.GetClip(), m_Layer.GetBone() ).c_str() );
	}

	std::string clips = m_Clips.GetName();
	if( Inspector::EditResource( "Clips", GetTypeId<ClipDictionary>(), clips ) )
	{
		SetClips( clips );
	}
	std::string stateMachine = m_StateMachine.GetName();
	if( Inspector::EditResource( "State machine", GetTypeId<AnimStateMachine>(), stateMachine ) )
	{
		SetStateMachine( stateMachine );
	}
	if( HasStateMachine() )
	{
		Editor_DrawStateMachine();
		return;
	}

	std::vector<std::string> clipNames;
	for( const AnimationClip& clip : GetLibrary().clips )
	{
		clipNames.push_back( clip.name );
	}

	std::string animation = m_Animation;
	if( Inspector::EditChoice( "Animation", animation, clipNames ) )
	{
		SetAnimation( animation );
	}
	Inspector::EditBool( "Loop", m_bLoopAnimation );
	Inspector::EditFloat( "Speed", m_AnimationSpeed, 0.01f );
	if( Inspector::EditFloat( "Fade", m_FadeSeconds, 0.01f ) )
	{
		m_FadeSeconds = Max( m_FadeSeconds, 0.0f );
	}
}

void AnimationComponent::SetClips( std::string_view name )
{
	m_Clips.SetName( name );
	ResolveClips();
}

void AnimationComponent::SetClips( const shared<ClipDictionary>& clips )
{
	m_Clips.Set( clips );
	StartStateMachine();
}

const AnimationLibrary& AnimationComponent::GetLibrary() const
{
	static const AnimationLibrary s_Empty;
	return m_Clips.GetPointer() != nullptr ? m_Clips.GetPointer()->GetLibrary() : s_Empty;
}

void AnimationComponent::SetAnimation( std::string_view clipName )
{
	SetAnimation( clipName, m_FadeSeconds );
}

void AnimationComponent::SetAnimation( std::string_view clipName, float fadeSeconds )
{
	// Note: Without a model the time doesn't advance, so a fade would never end
	m_Animation = clipName;
	m_Crossfade.Play( m_Animation, FindModelWithBones() != nullptr ? fadeSeconds : 0.0f );
}

void AnimationComponent::SetBlendSpace( const BlendSpace& space )
{
	SetBlendSpace( space, m_FadeSeconds );
}

void AnimationComponent::SetBlendSpace( const BlendSpace& space, float fadeSeconds )
{
	m_Crossfade.Play( space, m_BlendValue, FindModelWithBones() != nullptr ? fadeSeconds : 0.0f );
}

void AnimationComponent::SetBlendValue( float value )
{
	m_BlendValue = value;
	m_Crossfade.SetBlendValue( value );
}

void AnimationComponent::SetStateMachine( std::string_view name )
{
	m_StateMachine.SetName( name );
	ResolveStateMachine();
}

void AnimationComponent::PlayLayer( std::string_view clipName, std::string_view boneName, bool bLoop, float fadeSeconds )
{
	const Model* model = FindModelWithBones();
	if( model != nullptr )
	{
		m_Layer.Play( clipName, boneName, bLoop, fadeSeconds, GetLibrary(), model->GetSkeletonData() );
	}
}

void AnimationComponent::StopLayer( float fadeSeconds )
{
	m_Layer.Stop( fadeSeconds );
}

void AnimationComponent::SetAnimationTime( double seconds )
{
	const Model* model = FindModelWithBones();
	if( model == nullptr || HasStateMachine() )
		return;

	UpdateCrossfade();
	m_Crossfade.SetTime( seconds, GetLibrary() );
	ShowPose( *model );
}

void AnimationComponent::SetPose( const SkeletonPose& pose )
{
	PhysicsActor* actor = HasOwner() ? GetOwner()->GetActor() : nullptr;
	if( actor != nullptr )
	{
		actor->SetAnimationPose( pose );
	}
	else if( m_Skeleton != nullptr )
	{
		m_Skeleton->SetPose( pose );
	}
}

ModelComponent* AnimationComponent::FindModelComponent() const
{
	return HasOwner() ? GetOwner()->GetComponent<ModelComponent>() : nullptr;
}

const Model* AnimationComponent::FindModelWithBones() const
{
	const ModelComponent* modelComponent = FindModelComponent();
	const Model*          model          = modelComponent != nullptr ? modelComponent->GetModel() : nullptr;
	return model != nullptr && !model->GetSkeletonData().IsEmpty() ? model : nullptr;
}

bool AnimationComponent::FitsModel( const Model& model ) const
{
	const ClipDictionary* clips = m_Clips.GetPointer();
	return clips != nullptr && clips->GetSkeleton().GetName() == model.GetSkeletonName();
}

void AnimationComponent::ResolveClips()
{
	if( !App::GetSession().GetResourceManager().Resolve( m_Clips ) )
	{
		GAIA_ERROR( "AnimationComponent: failed to load the clips {}", m_Clips.GetName() );
	}
	StartStateMachine();
}

void AnimationComponent::ResolveStateMachine()
{
	if( !App::GetSession().GetResourceManager().Resolve( m_StateMachine ) )
	{
		GAIA_ERROR( "AnimationComponent: failed to load the state machine {}", m_StateMachine.GetName() );
	}
	StartStateMachine();
}

void AnimationComponent::StartStateMachine()
{
	m_StatePlayer    = AnimStateMachinePlayer();
	m_CheckedModel   = nullptr;
	m_bCheckedStates = false;
	if( m_StateMachine.GetPointer() != nullptr )
	{
		m_StatePlayer.Start( m_StateMachine.GetPointer()->GetData(), GetLibrary() );
	}
}

void AnimationComponent::CheckModel( const Model& model )
{
	if( m_CheckedModel == &model )
		return;

	m_CheckedModel              = &model;
	const ClipDictionary* clips = m_Clips.GetPointer();
	if( clips != nullptr && !FitsModel( model ) )
	{
		const std::string& skeleton = model.GetSkeletonName();
		GAIA_WARN( "AnimationComponent: {} is for the skeleton {}, but the model {} has {}, so it stays at rest", clips->GetName(), clips->GetSkeleton().GetName(), model.GetName(), skeleton.empty() ? "none" : skeleton );
	}
	else if( m_Clips.GetName().empty() && ( HasStateMachine() || !m_Animation.empty() ) )
	{
		GAIA_WARN( "AnimationComponent: it has no clips for the model {}, so it stays at rest", model.GetName() );
	}
}

void AnimationComponent::CheckStateClips()
{
	if( m_bCheckedStates || m_Clips.GetPointer() == nullptr )
		return;

	m_bCheckedStates                 = true;
	const AnimStateMachineData& data = m_StateMachine.GetPointer()->GetData();
	for( u32 i = 0; i < data.states.size(); ++i )
	{
		for( const std::string& clip : data.states[i].GetClips() )
		{
			CheckStateClip( i, clip );
		}
	}
}

void AnimationComponent::CheckStateClip( u32 stateIndex, const std::string& clipName ) const
{
	const AnimStateMachineData& data  = m_StateMachine.GetPointer()->GetData();
	const AnimState&            state = data.states[stateIndex];
	const AnimationClip*        clip  = GetLibrary().FindClip( clipName );
	if( clip == nullptr )
	{
		GAIA_WARN( "AnimationComponent: state {} of {} plays {}, which {} doesn't have", state.name, m_StateMachine.GetName(), clipName, m_Clips.GetName() );
		return;
	}
	if( Contains( state.speedClips, clipName ) && clip->groundSpeed <= 0.0f )
	{
		GAIA_WARN( "AnimationComponent: state {} of {} leaves out {}, which has no ground speed", state.name, m_StateMachine.GetName(), clipName );
		return;
	}

	std::vector<std::string> marks = { state.startMark };
	for( const AnimTransition& transition : data.transitions )
	{
		if( transition.from == stateIndex && ( transition.waitClip.empty() || transition.waitClip == clipName ) )
		{
			marks.push_back( transition.mark );
		}
	}
	SortUnique( marks );
	for( const std::string& mark : marks )
	{
		if( !mark.empty() && clip->FindMark( mark ) == nullptr )
		{
			GAIA_WARN( "AnimationComponent: state {} of {} looks for the mark {} in {}, which doesn't have it", state.name, m_StateMachine.GetName(), mark, clipName );
		}
	}
}

void AnimationComponent::Editor_DrawStateMachine()
{
	Inspector::ShowNote( std::format( "It is in the state {}", m_StatePlayer.GetState()->name ).c_str() );

	const AnimStateMachineData& data = m_StateMachine.GetPointer()->GetData();
	for( u32 i = 0; i < data.parameters.size(); ++i )
	{
		const AnimParameter& parameter = data.parameters[i];
		if( parameter.type == AnimParameterType::Number )
		{
			float value = m_StatePlayer.GetParameterValue( i );
			if( Inspector::EditFloat( parameter.name.c_str(), value, 0.01f ) )
			{
				SetParameter( parameter.name, value );
			}
		}
		else
		{
			bool bValue = m_StatePlayer.GetParameterValue( i ) != 0.0f;
			if( Inspector::EditBool( parameter.name.c_str(), bValue ) )
			{
				SetParameter( parameter.name, bValue );
			}
		}
	}
	for( const std::string& trigger : data.triggers )
	{
		if( Inspector::ShowButton( trigger.c_str() ) )
		{
			SetTrigger( trigger );
		}
	}
}

void AnimationComponent::UpdateCrossfade()
{
	const bool bBlends = m_Crossfade.GetBlendPlayer() != nullptr;
	if( m_Crossfade.GetClipCount() == 0 || ( !bBlends && m_Crossfade.GetClip() != m_Animation ) )
	{
		m_Crossfade.Play( m_Animation, 0.0f );
	}
	m_Crossfade.SetLoop( m_bLoopAnimation );
	m_Crossfade.SetSpeed( m_AnimationSpeed );
}

void AnimationComponent::ShowPose( const Model& model )
{
	AnimPose pose( model.GetDofData() );
	if( FitsModel( model ) )
	{
		if( HasStateMachine() )
		{
			m_StatePlayer.WritePose( pose );
		}
		else
		{
			m_Crossfade.WritePose( GetLibrary(), pose );
		}
		m_Layer.WritePose( GetLibrary(), pose );
	}
	SetPose( pose.GetSkeletonPose() );
}
