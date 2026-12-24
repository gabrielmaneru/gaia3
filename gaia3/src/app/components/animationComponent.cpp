#include "animationComponent.h"

#include <app/components/modelComponent.h>
#include <app/editor/inspector.h>
#include <app/scene/entity.h>
#include <core/animation/clipSampling.h>
#include <core/gfx/model.h>
#include <core/math/mathHelpers.h>
#include <core/physics/physicsActor.h>

#include <cmath>
#include <vector>

RTTI_DEFINE_COMP( AnimationComponent,
                  RTTI_PROPERTY( m_Animation ),
                  RTTI_PROPERTY( m_bLoopAnimation ),
                  RTTI_PROPERTY( m_AnimationSpeed ) )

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
	SetAnimationTime( m_AnimationTime + static_cast<double>( deltaTime ) * static_cast<double>( m_AnimationSpeed ) );
}

void AnimationComponent::Editor_OnPropertyChanged( std::string_view propertyName )
{
	if( propertyName == "m_Animation" )
	{
		m_AnimationTime = 0.0;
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
}

void AnimationComponent::SetAnimation( std::string_view clipName )
{
	m_Animation     = clipName;
	m_AnimationTime = 0.0;
}

void AnimationComponent::SetAnimationTime( double seconds )
{
	const ModelComponent* modelComponent = FindModelComponent();
	const Model*          model          = modelComponent != nullptr ? modelComponent->GetModel() : nullptr;
	if( model == nullptr || model->GetSkeletonData().IsEmpty() )
		return;

	const AnimationLibrary& animationLib = model->GetAnimationLib();
	const AnimationClip*    clip         = m_Animation.empty() ? nullptr : animationLib.FindClip( m_Animation );
	if( clip != nullptr )
	{
		const double length = clip->GetLength();
		m_AnimationTime     = seconds;
		if( m_bLoopAnimation && length > 0.0 )
		{
			m_AnimationTime = std::fmod( m_AnimationTime, length );
			if( m_AnimationTime < 0.0 )
			{
				m_AnimationTime += length;
			}
		}
		else
		{
			m_AnimationTime = Clamp( m_AnimationTime, 0.0, length );
		}
	}

	SkeletonPose pose;
	SampleClip( clip, m_AnimationTime, model->GetSkeletonData(), pose );
	SetPose( pose );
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
