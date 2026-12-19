#include "animationComponent.h"

#include <components/modelComponent.h>
#include <components/rigidBodyComponent.h>
#include <editor/inspector.h>
#include <gfx/model.h>
#include <math/mathHelpers.h>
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
	if( ModelComponent* modelComponent = FindModelComponent() )
	{
		modelComponent->ResetSkeleton();
	}
}

void AnimationComponent::OnPropertyChanged( std::string_view propertyName )
{
	if( propertyName == "m_Animation" )
	{
		m_AnimationTime = 0.0;
	}
}

void AnimationComponent::Update( float deltaTime )
{
	// Todo: Blend both, so a character can go from its animation to a ragdoll and back
	if( IsPosedByBodies() )
		return;

	ModelComponent* modelComponent = FindModelComponent();
	const Model*    model          = modelComponent != nullptr ? modelComponent->GetModel() : nullptr;
	if( model == nullptr || model->GetSkeletonData().IsEmpty() )
		return;

	const AnimationLibrary& animationLib = model->GetAnimationLib();
	const AnimationClip*    clip         = m_Animation.empty() ? nullptr : animationLib.FindClip( m_Animation );
	if( clip != nullptr )
	{
		const double length = clip->GetLength();
		m_AnimationTime += static_cast<double>( deltaTime ) * static_cast<double>( m_AnimationSpeed );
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
	if( IsPosedByBodies() )
	{
		Inspector::ShowNote( "The bodies of the RigidBodyComponent pose this model, so it plays no clips" );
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

bool AnimationComponent::IsPosedByBodies() const
{
	const RigidBodyComponent* body = HasOwner() ? GetOwner()->GetComponent<RigidBodyComponent>() : nullptr;
	return body != nullptr && body->PosesBones();
}
