#include "clipPlayer.h"

#include <core/animation/clipSampling.h>
#include <core/math/mathHelpers.h>

#include <math.h>

void ClipPlayer::SetClip( std::string_view name )
{
	m_Clip = name;
	m_Time = 0.0;
}

void ClipPlayer::SetTime( double seconds, const AnimationLibrary& library )
{
	const AnimationClip* clip = FindClip( library );
	if( clip == nullptr )
		return;

	const double length = clip->GetLength();
	if( m_bLoop && length > 0.0 )
	{
		m_Time = fmod( seconds, length );
		if( m_Time < 0.0 )
		{
			m_Time += length;
		}
	}
	else
	{
		m_Time = Clamp( seconds, 0.0, length );
	}
}

void ClipPlayer::Advance( float deltaTime, const AnimationLibrary& library )
{
	SetTime( m_Time + static_cast<double>( deltaTime ) * static_cast<double>( m_Speed ), library );
}

void ClipPlayer::WritePose( const AnimationLibrary& library, AnimationPose& pose ) const
{
	const AnimationClip* clip = FindClip( library );
	if( clip != nullptr )
	{
		SampleClip( *clip, m_Time, pose );
	}
}

const AnimationClip* ClipPlayer::FindClip( const AnimationLibrary& library ) const
{
	return m_Clip.empty() ? nullptr : library.FindClip( m_Clip );
}
