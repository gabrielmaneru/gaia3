#include "crossfade.h"

#include <core/animation/poseBlending.h>
#include <core/math/mathHelpers.h>

#include <utility>

void Crossfade::Play( std::string_view clip, float fadeSeconds )
{
	Entry entry;
	entry.clip.SetClip( clip );
	AddEntry( entry, fadeSeconds );
}

void Crossfade::Play( const BlendSpace& space, float value, float fadeSeconds )
{
	Entry entry;
	entry.bBlends = true;
	entry.blend.SetSpace( space );
	if( GetBlendPlayer() != nullptr )
	{
		entry.blend.ContinueFrom( *GetBlendPlayer() );
	}
	entry.blend.JumpToValue( value );
	AddEntry( entry, fadeSeconds );
}

void Crossfade::FadeToMask( const DofSet& mask, float fadeSeconds )
{
	if( m_Entries.empty() )
		return;

	Entry entry    = m_Entries.back();
	entry.mask     = mask;
	entry.fadeTime = 0.0f;
	AddEntry( entry, fadeSeconds );
}

void Crossfade::SetLoop( bool bLoop )
{
	if( !m_Entries.empty() )
	{
		m_Entries.back().clip.SetLoop( bLoop );
	}
}

void Crossfade::SetSpeed( float speed )
{
	if( !m_Entries.empty() )
	{
		m_Entries.back().clip.SetSpeed( speed );
	}
}

void Crossfade::SetBlendValue( float value )
{
	if( !m_Entries.empty() )
	{
		m_Entries.back().blend.SetValue( value );
	}
}

void Crossfade::SetBlendPhase( float phase )
{
	if( !m_Entries.empty() )
	{
		m_Entries.back().blend.SetPhase( phase );
	}
}

void Crossfade::SetBlendSpace( const BlendSpace& space )
{
	if( GetBlendPlayer() == nullptr )
		return;

	BlendPlayer player;
	player.SetSpace( space );
	player.ContinueFrom( *GetBlendPlayer() );
	player.JumpToValue( GetBlendPlayer()->GetValue() );
	m_Entries.back().blend = player;
}

void Crossfade::SetMask( const DofSet& mask )
{
	if( !m_Entries.empty() )
	{
		m_Entries.back().mask = mask;
	}
}

void Crossfade::SetTime( double seconds, const AnimationLibrary& library )
{
	if( m_Entries.empty() )
		return;

	m_Entries.erase( m_Entries.begin(), m_Entries.end() - 1 );
	m_Entries.back().fadeSeconds = 0.0f;
	m_Entries.back().clip.SetTime( seconds, library );
}

std::string_view Crossfade::GetClip() const
{
	return m_Entries.empty() ? std::string_view() : std::string_view( m_Entries.back().clip.GetClip() );
}

double Crossfade::GetTime() const
{
	return m_Entries.empty() ? 0.0 : m_Entries.back().clip.GetTime();
}

const BlendPlayer* Crossfade::GetBlendPlayer() const
{
	return !m_Entries.empty() && m_Entries.back().bBlends ? &m_Entries.back().blend : nullptr;
}

float Crossfade::GetPoseBlendValue() const
{
	float value = 0.0f;
	for( u32 i = 0; i < m_Entries.size(); ++i )
	{
		value += m_Entries[i].bBlends ? m_Entries[i].blend.GetValue() * GetClipShare( i ) : 0.0f;
	}
	return value;
}

void Crossfade::Advance( float deltaTime, const AnimationLibrary& library )
{
	size_t firstSeen = 0;
	for( size_t i = 0; i < m_Entries.size(); ++i )
	{
		Entry& entry = m_Entries[i];
		entry.Advance( deltaTime, library );
		if( entry.GetWeight() >= 1.0f )
		{
			firstSeen = i;
		}
	}
	m_Entries.erase( m_Entries.begin(), m_Entries.begin() + static_cast<i64>( firstSeen ) );
}

void Crossfade::WritePose( const AnimationLibrary& library, AnimPose& pose ) const
{
	if( m_Entries.empty() )
		return;

	if( m_Entries.size() == 1 )
	{
		m_Entries.front().WritePose( library, pose );
		return;
	}

	const AnimPose empty   = pose.GetEmptyOver();
	AnimPose       blended = empty;
	m_Entries.front().WritePose( library, blended );
	for( size_t i = 1; i < m_Entries.size(); ++i )
	{
		AnimPose next = empty;
		m_Entries[i].WritePose( library, next );
		BlendPoses( blended, next, m_Entries[i].GetWeight(), blended );
	}
	pose.WriteOver( blended );
}

float Crossfade::GetClipShare( u32 index ) const
{
	// Note: There is nothing under the first one, so it is always whole
	float share = index == 0 ? 1.0f : m_Entries[index].GetWeight();
	for( size_t i = index + 1; i < m_Entries.size(); ++i )
	{
		share *= 1.0f - m_Entries[i].GetWeight();
	}
	return share;
}

float Crossfade::GetDofShare( DofId id ) const
{
	float share = 0.0f;
	for( u32 i = 0; i < m_Entries.size(); ++i )
	{
		const Entry& entry = m_Entries[i];
		if( ( entry.bBlends || !entry.clip.GetClip().empty() ) && ( !entry.mask.has_value() || entry.mask->Has( id ) ) )
		{
			share += GetClipShare( i );
		}
	}
	return share;
}

void Crossfade::Entry::Advance( float deltaTime, const AnimationLibrary& library )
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

void Crossfade::Entry::WritePose( const AnimationLibrary& library, AnimPose& pose ) const
{
	AnimPose written = pose.GetEmptyOver();
	if( bBlends )
	{
		blend.WritePose( library, written );
	}
	else
	{
		clip.WritePose( library, written );
	}

	if( mask.has_value() )
	{
		pose.WriteOver( written, *mask );
	}
	else
	{
		pose.WriteOver( written );
	}
}

float Crossfade::Entry::GetWeight() const
{
	return fadeSeconds > 0.0f ? SmoothStep( fadeTime / fadeSeconds ) : 1.0f;
}

void Crossfade::AddEntry( Entry entry, float fadeSeconds )
{
	if( fadeSeconds <= 0.0f )
	{
		m_Entries.clear();
	}
	else if( m_Entries.size() > 1 && m_Entries.back().fadeTime == 0.0f )
	{
		// Note: It was never seen, so changing many times in the same frame doesn't pile up clips
		m_Entries.pop_back();
	}

	entry.fadeSeconds = m_Entries.empty() ? 0.0f : fadeSeconds;
	m_Entries.push_back( std::move( entry ) );
}
