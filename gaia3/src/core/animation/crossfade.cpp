#include "crossfade.h"

#include <core/animation/poseBlending.h>
#include <core/math/mathHelpers.h>

#include <utility>

void Crossfade::Play( std::string_view clip, float fadeSeconds )
{
	Layer layer;
	layer.clip.SetClip( clip );
	AddLayer( layer, fadeSeconds );
}

void Crossfade::Play( const BlendSpace& space, float value, float fadeSeconds )
{
	Layer layer;
	layer.bBlends = true;
	layer.blend.SetSpace( space );
	layer.blend.JumpToValue( value );
	AddLayer( layer, fadeSeconds );
}

void Crossfade::SetLoop( bool bLoop )
{
	if( !m_Layers.empty() )
	{
		m_Layers.back().clip.SetLoop( bLoop );
	}
}

void Crossfade::SetSpeed( float speed )
{
	if( !m_Layers.empty() )
	{
		m_Layers.back().clip.SetSpeed( speed );
	}
}

void Crossfade::SetBlendValue( float value )
{
	if( !m_Layers.empty() )
	{
		m_Layers.back().blend.SetValue( value );
	}
}

void Crossfade::SetTime( double seconds, const AnimationLibrary& library )
{
	if( m_Layers.empty() )
		return;

	m_Layers.erase( m_Layers.begin(), m_Layers.end() - 1 );
	m_Layers.back().fadeSeconds = 0.0f;
	m_Layers.back().clip.SetTime( seconds, library );
}

std::string_view Crossfade::GetClip() const
{
	return m_Layers.empty() ? std::string_view() : std::string_view( m_Layers.back().clip.GetClip() );
}

double Crossfade::GetTime() const
{
	return m_Layers.empty() ? 0.0 : m_Layers.back().clip.GetTime();
}

const BlendPlayer* Crossfade::GetBlendPlayer() const
{
	return !m_Layers.empty() && m_Layers.back().bBlends ? &m_Layers.back().blend : nullptr;
}

void Crossfade::Advance( float deltaTime, const AnimationLibrary& library )
{
	size_t firstSeen = 0;
	for( size_t i = 0; i < m_Layers.size(); ++i )
	{
		Layer& layer = m_Layers[i];
		layer.Advance( deltaTime, library );
		if( layer.GetWeight() >= 1.0f )
		{
			firstSeen = i;
		}
	}
	m_Layers.erase( m_Layers.begin(), m_Layers.begin() + static_cast<i64>( firstSeen ) );
}

void Crossfade::GetPose( const AnimationLibrary& library, const SkeletonData& skeletonData, SkeletonPose& outPose ) const
{
	if( m_Layers.empty() )
	{
		outPose = skeletonData.GetRestPose();
		return;
	}

	m_Layers.front().GetPose( library, skeletonData, outPose );
	for( size_t i = 1; i < m_Layers.size(); ++i )
	{
		SkeletonPose pose;
		m_Layers[i].GetPose( library, skeletonData, pose );
		BlendPoses( outPose, pose, m_Layers[i].GetWeight(), outPose );
	}
}

float Crossfade::GetClipShare( u32 index ) const
{
	// Note: There is nothing under the first one, so it is always whole
	float share = index == 0 ? 1.0f : m_Layers[index].GetWeight();
	for( size_t i = index + 1; i < m_Layers.size(); ++i )
	{
		share *= 1.0f - m_Layers[i].GetWeight();
	}
	return share;
}

void Crossfade::Layer::Advance( float deltaTime, const AnimationLibrary& library )
{
	fadeTime += deltaTime;
	if( bBlends )
	{
		blend.Advance( deltaTime, library );
	}
	else
	{
		clip.Advance( deltaTime, library );
	}
}

void Crossfade::Layer::GetPose( const AnimationLibrary& library, const SkeletonData& skeletonData, SkeletonPose& outPose ) const
{
	if( bBlends )
	{
		blend.GetPose( library, skeletonData, outPose );
	}
	else
	{
		clip.GetPose( library, skeletonData, outPose );
	}
}

float Crossfade::Layer::GetWeight() const
{
	return fadeSeconds > 0.0f ? SmoothStep( fadeTime / fadeSeconds ) : 1.0f;
}

void Crossfade::AddLayer( Layer layer, float fadeSeconds )
{
	if( fadeSeconds <= 0.0f )
	{
		m_Layers.clear();
	}
	else if( m_Layers.size() > 1 && m_Layers.back().fadeTime == 0.0f )
	{
		// Note: It was never seen, so changing many times in the same frame doesn't pile up clips
		m_Layers.pop_back();
	}

	layer.fadeSeconds = m_Layers.empty() ? 0.0f : fadeSeconds;
	m_Layers.push_back( std::move( layer ) );
}
