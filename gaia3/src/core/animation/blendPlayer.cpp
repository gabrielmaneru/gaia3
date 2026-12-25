#include "blendPlayer.h"

#include <core/animation/clipSampling.h>
#include <core/animation/poseBlending.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/system/log.h>

#include <math.h>

void BlendPlayer::SetSpace( const BlendSpace& space )
{
	for( size_t i = 1; i < space.points.size(); ++i )
	{
		GAIA_ASSERT( space.points[i - 1].value < space.points[i].value );
	}
	m_Space = space;
	m_Phase = 0.0;
	m_OwnPhases.assign( space.points.size(), 0.0 );
}

void BlendPlayer::ContinueFrom( const BlendPlayer& other )
{
	const std::vector<BlendPoint>& others = other.m_Space.points;
	if( others.empty() )
		return;

	// Note: From the clip that is seen the least to the one that is seen the most, so the last one decides the step
	const BlendSpace::Mix mix = other.m_Space.GetMix( other.m_Value );
	std::vector<u32>      order;
	for( u32 i = 0; i < others.size(); ++i )
	{
		order.push_back( i );
	}
	order.push_back( mix.weight < 0.5f ? mix.second : mix.first );
	order.push_back( mix.weight < 0.5f ? mix.first : mix.second );

	for( const u32 i : order )
	{
		for( u32 j = 0; j < m_Space.points.size(); ++j )
		{
			if( m_Space.points[j].clip == others[i].clip )
			{
				( m_Space.points[j].bInStep ? m_Phase : m_OwnPhases[j] ) = other.GetPointPhase( i );
			}
		}
	}
}

void BlendPlayer::JumpToValue( float value )
{
	m_Value       = value;
	m_WantedValue = value;
}

const BlendPoint* BlendPlayer::GetMainPoint() const
{
	if( m_Space.points.empty() )
		return nullptr;

	const BlendSpace::Mix mix = m_Space.GetMix( m_Value );
	return &m_Space.points[mix.weight < 0.5f ? mix.first : mix.second];
}

double BlendPlayer::GetStepRate( const AnimationLibrary& library ) const
{
	if( m_Space.points.empty() )
		return 0.0;

	const BlendSpace::Mix mix    = m_Space.GetMix( m_Value );
	const double          first  = GetStepLength( mix.first, library );
	const double          second = GetStepLength( mix.second, library );
	if( first <= 0.0 && second <= 0.0 )
		return 0.0;

	// Note: Mixed with a clip without steps, the steps get shorter by themselves, so they keep their pace
	if( first <= 0.0 || second <= 0.0 )
		return 1.0 / Max( first, second );

	// Note: How far the entity goes in one turn of the phase. Mixing the seconds instead would make the feet slide
	const double weight      = static_cast<double>( mix.weight );
	const double firstMoves  = static_cast<double>( m_Space.points[mix.first].value ) * first;
	const double secondMoves = static_cast<double>( m_Space.points[mix.second].value ) * second;
	const double moves       = firstMoves + ( secondMoves - firstMoves ) * weight;
	if( fabs( moves ) < static_cast<double>( eps_6 ) )
		return 1.0 / ( first + ( second - first ) * weight );

	return static_cast<double>( m_Value ) / moves;
}

void BlendPlayer::Advance( float deltaTime, const AnimationLibrary& library )
{
	if( m_Space.points.empty() )
		return;

	MoveValue( deltaTime );

	m_Phase += static_cast<double>( deltaTime ) * GetStepRate( library );
	m_Phase -= floor( m_Phase );

	for( u32 i = 0; i < m_OwnPhases.size(); ++i )
	{
		const BlendPoint&    point = m_Space.points[i];
		const AnimationClip* clip  = library.FindClip( point.clip );
		if( !point.bInStep && clip != nullptr && clip->GetLength() > 0.0 )
		{
			m_OwnPhases[i] += static_cast<double>( deltaTime ) * static_cast<double>( GetOwnSpeed( i ) ) / clip->GetLength();
			m_OwnPhases[i] -= floor( m_OwnPhases[i] );
		}
	}
}

void BlendPlayer::WritePose( const AnimationLibrary& library, AnimPose& pose ) const
{
	if( m_Space.points.empty() )
		return;

	const BlendSpace::Mix mix = m_Space.GetMix( m_Value );
	if( IsSameClip( mix.first, mix.second ) )
	{
		WritePointPose( mix.first, library, pose );
		return;
	}

	AnimPose first  = pose.GetEmptyOver();
	AnimPose second = first;
	WritePointPose( mix.first, library, first );
	WritePointPose( mix.second, library, second );
	BlendPoses( first, second, mix.weight, first );
	pose.WriteOver( first );
}

void BlendPlayer::MoveValue( float deltaTime )
{
	const std::vector<BlendPoint>& points = m_Space.points;
	if( m_Space.secondsPerPoint <= 0.0f )
	{
		m_Value = m_WantedValue;
		return;
	}

	// Note: Moves along the list, where 1.5 is half way from the second point to the third. Outside the list only the pace changes, so that part
	// isn't limited
	const BlendSpace::Mix from     = m_Space.GetMix( m_Value );
	const BlendSpace::Mix to       = m_Space.GetMix( m_WantedValue );
	const float           place    = static_cast<float>( from.first ) + from.weight;
	const float           distance = static_cast<float>( to.first ) + to.weight - place;
	const float           limit    = deltaTime / m_Space.secondsPerPoint;
	if( fabsf( distance ) <= limit )
	{
		m_Value = m_WantedValue;
		return;
	}

	const float newPlace = place + ( distance > 0.0f ? limit : -limit );
	const u32   first    = static_cast<u32>( newPlace );
	const u32   second   = Min( first + 1, static_cast<u32>( points.size() ) - 1 );
	m_Value              = points[first].value + ( points[second].value - points[first].value ) * ( newPlace - static_cast<float>( first ) );
}

bool BlendPlayer::IsSameClip( u32 a, u32 b ) const
{
	return m_Space.points[a].clip == m_Space.points[b].clip && m_Space.points[a].bInStep == m_Space.points[b].bInStep;
}

u32 BlendPlayer::FindFirstWithClip( u32 point ) const
{
	u32 first = 0;
	while( !IsSameClip( first, point ) )
	{
		++first;
	}
	return first;
}

double BlendPlayer::GetPointPhase( u32 point ) const
{
	return m_Space.points[point].bInStep ? m_Phase : m_OwnPhases[FindFirstWithClip( point )];
}

float BlendPlayer::GetOwnSpeed( u32 point ) const
{
	const BlendSpace::Mix mix     = m_Space.GetMix( m_Value );
	const bool            bFirst  = IsSameClip( mix.first, point );
	const bool            bSecond = IsSameClip( mix.second, point );
	const float           first   = m_Space.points[mix.first].playSpeed;
	const float           second  = m_Space.points[mix.second].playSpeed;
	if( bFirst && bSecond )
		return first + ( second - first ) * mix.weight;

	return bFirst ? first : bSecond ? second
	                                : m_Space.points[point].playSpeed;
}

double BlendPlayer::GetStepLength( u32 point, const AnimationLibrary& library ) const
{
	const BlendPoint&    blendPoint = m_Space.points[point];
	const AnimationClip* clip       = library.FindClip( blendPoint.clip );
	return blendPoint.bInStep && clip != nullptr && blendPoint.playSpeed > 0.0f ? clip->GetLength() / static_cast<double>( blendPoint.playSpeed ) : 0.0;
}

void BlendPlayer::WritePointPose( u32 point, const AnimationLibrary& library, AnimPose& pose ) const
{
	const AnimationClip* clip = library.FindClip( m_Space.points[point].clip );
	if( clip != nullptr )
	{
		SampleClip( *clip, GetPointPhase( point ) * clip->GetLength(), pose );
	}
}
