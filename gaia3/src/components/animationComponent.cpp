#include "animationComponent.h"

#include <components/modelComponent.h>
#include <core/time.h>
#include <editor/inspector.h>
#include <gfx/model.h>
#include <scene/entity.h>

#include <cmath>
#include <vector>

RTTI_DEFINE_COMP( AnimationComponent,
                  RTTI_PROPERTY( m_Animation ),
                  RTTI_PROPERTY( m_bLoopAnimation ),
                  RTTI_PROPERTY( m_AnimationSpeed ) )

void AnimationComponent::OnRemoveComponent()
{
	// Note: The model goes back to rest once nothing poses it
	ModelComponent* modelComponent = FindModelComponent();
	if( modelComponent != nullptr && modelComponent->GetModel() != nullptr && !modelComponent->GetSkeleton().IsEmpty() )
	{
		modelComponent->GetSkeleton().Reset( modelComponent->GetModel()->GetSkeletonData() );
	}
}

void AnimationComponent::OnPropertyChanged( std::string_view propertyName )
{
	if( propertyName == "m_Animation" )
	{
		m_AnimationTime = 0.0;
	}
}

void AnimationComponent::Update()
{
	ModelComponent* modelComponent = FindModelComponent();
	const Model*    model          = modelComponent != nullptr ? modelComponent->GetModel() : nullptr;
	if( model == nullptr || model->GetSkeletonData().IsEmpty() )
		return;

	const AnimationLibrary& animationLib = model->GetAnimationLib();
	const AnimationClip*    clip         = m_Animation.empty() ? nullptr : animationLib.FindClip( m_Animation );
	if( clip != nullptr )
	{
		const double length = clip->GetLength();
		m_AnimationTime += static_cast<double>( Time::GetFrameTime() ) * static_cast<double>( m_AnimationSpeed );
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
			m_AnimationTime = m_AnimationTime < 0.0 ? 0.0 : ( m_AnimationTime > length ? length : m_AnimationTime );
		}
	}

	Skeleton& skeleton = modelComponent->GetSkeleton();
	animationLib.Sample( clip, m_AnimationTime, model->GetSkeletonData(), skeleton );
	skeleton.Pose( model->GetSkeletonData() );
}

void AnimationComponent::DrawInspector()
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

ModelComponent* AnimationComponent::FindModelComponent() const
{
	return HasOwner() ? GetOwner()->GetComponent<ModelComponent>() : nullptr;
}
