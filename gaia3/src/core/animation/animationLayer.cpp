#include "animationLayer.h"

#include <core/math/mathHelpers.h>
#include <core/system/log.h>

namespace
{
// Note: Empty without the bone
DofSet GetMask( std::string_view name, const SkeletonData& skeletonData )
{
	DofSet    mask;
	const u32 first = skeletonData.FindBone( name );
	if( first != SkeletonData::kNoParent )
	{
		for( u32 bone = first; bone < skeletonData.bones[first].end; ++bone )
		{
			mask.AddBone( bone );
		}
	}
	return mask;
}
} // namespace

AnimationLayer::AnimationLayer()
{
	m_Crossfade.Play( "", 0.0f );
}

void AnimationLayer::Play( std::string_view clip, std::string_view bone, bool bLoop, float fadeSeconds, const AnimationLibrary& library, const SkeletonData& skeletonData )
{
	const AnimationClip* found = library.FindClip( clip );
	const DofSet         mask  = GetMask( bone, skeletonData );
	if( found == nullptr || mask.IsEmpty() )
	{
		GAIA_WARN( "Animation layer: clip {} or bone {} is not in the model", clip, bone );
		Stop( fadeSeconds );
		return;
	}

	const bool bOnlyBone = IsPlaying() && m_Clip == clip && m_Bone != bone;
	m_Clip               = clip;
	m_Bone               = bone;
	m_bLoop              = bLoop;
	m_FadeSeconds        = bLoop ? fadeSeconds : Min( fadeSeconds, static_cast<float>( found->GetLength() ) * 0.5f );
	if( bOnlyBone )
	{
		m_Crossfade.FadeToMask( mask, m_FadeSeconds );
	}
	else
	{
		m_Crossfade.Play( clip, m_FadeSeconds );
		m_Crossfade.SetMask( mask );
	}
	m_Crossfade.SetLoop( bLoop );
}

void AnimationLayer::Stop( float fadeSeconds )
{
	// Note: Stopping again doesn't make the fade longer, but it can end it
	if( IsPlaying() || fadeSeconds <= 0.0f )
	{
		m_Crossfade.Play( "", fadeSeconds );
	}
}

void AnimationLayer::Advance( float deltaTime, const AnimationLibrary& library, const SkeletonData& skeletonData )
{
	m_Crossfade.Advance( deltaTime, library );
	if( !IsPlaying() )
		return;

	m_Crossfade.SetMask( GetMask( m_Bone, skeletonData ) );

	const AnimationClip* clip = library.FindClip( m_Clip );
	if( clip != nullptr && !m_bLoop )
	{
		const float left = static_cast<float>( clip->GetLength() - m_Crossfade.GetTime() );
		if( left <= m_FadeSeconds )
		{
			Stop( left );
		}
	}
}
