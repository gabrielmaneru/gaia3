#include "animationComponent.h"

#include <app/components/modelComponent.h>
#include <app/editor/inspector.h>
#include <app/scene/entity.h>
#include <core/gfx/model.h>
#include <core/math/mathHelpers.h>
#include <core/physics/physicsActor.h>

#include <format>
#include <string>
#include <vector>

RTTI_DEFINE_COMP( AnimationComponent,
                  RTTI_PROPERTY( m_Animation ),
                  RTTI_PROPERTY( m_bLoopAnimation ),
                  RTTI_PROPERTY( m_AnimationSpeed ),
                  RTTI_PROPERTY( m_FadeSeconds ) )

void AnimationComponent::OnAddComponent()
{
	GetOwner()->AssignSkeleton();
}

void AnimationComponent::OnRemoveComponent()
{
	m_Skeleton.reset();
	GetOwner()->AssignSkeleton();
}

void AnimationComponent::Update( float deltaTime )
{
	const Model* model = FindModelWithBones();
	if( model == nullptr )
		return;

	UpdateCrossfade();
	m_Crossfade.Advance( deltaTime, model->GetAnimationLib() );
	m_Layer.Advance( deltaTime, model->GetAnimationLib(), model->GetSkeletonData() );
	ShowPose( *model );
}

void AnimationComponent::Editor_OnPropertyChanged( std::string_view propertyName )
{
	if( propertyName == "m_Animation" )
	{
		m_Crossfade.Play( m_Animation, 0.0f );
	}
}

void AnimationComponent::Editor_DrawInspector()
{
	const ModelComponent* modelComponent = FindModelComponent();
	const Model*          model          = modelComponent != nullptr ? modelComponent->GetModel() : nullptr;
	if( modelComponent == nullptr )
	{
		Inspector::ShowNote( "Plays the clips of a ModelComponent on this entity, add one to animate" );
	}
	else if( model != nullptr && model->GetAnimationLib().clips.empty() )
	{
		Inspector::ShowNote( "This model has no clips" );
	}
	const PhysicsActor* actor = HasOwner() ? GetOwner()->GetActor() : nullptr;
	if( actor != nullptr && actor->MovesBones() )
	{
		Inspector::ShowNote( "The bodies of the PhysicsComponent move the bones, so the clip plays without being seen" );
	}

	if( m_Crossfade.GetBlendPlayer() != nullptr )
	{
		Inspector::ShowNote( "It plays a blend space now. Choosing an animation plays that one instead" );
	}

	if( m_Layer.IsPlaying() )
	{
		Inspector::ShowNote( std::format( "A layer plays {} from the bone {}, over the animation", m_Layer.GetClip(), m_Layer.GetBone() ).c_str() );
	}

	std::vector<std::string> clipNames;
	if( model != nullptr )
	{
		for( const AnimationClip& clip : model->GetAnimationLib().clips )
		{
			clipNames.push_back( clip.name );
		}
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

void AnimationComponent::PlayLayer( std::string_view clipName, std::string_view boneName, bool bLoop, float fadeSeconds )
{
	const Model* model = FindModelWithBones();
	if( model != nullptr )
	{
		m_Layer.Play( clipName, boneName, bLoop, fadeSeconds, model->GetAnimationLib(), model->GetSkeletonData() );
	}
}

void AnimationComponent::StopLayer( float fadeSeconds )
{
	m_Layer.Stop( fadeSeconds );
}

void AnimationComponent::SetAnimationTime( double seconds )
{
	const Model* model = FindModelWithBones();
	if( model == nullptr )
		return;

	UpdateCrossfade();
	m_Crossfade.SetTime( seconds, model->GetAnimationLib() );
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
	AnimationPose pose( model.GetDofData() );
	m_Crossfade.WritePose( model.GetAnimationLib(), pose );
	m_Layer.WritePose( model.GetAnimationLib(), pose );
	SetPose( pose.GetSkeletonPose() );
}
