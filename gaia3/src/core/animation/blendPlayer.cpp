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
	m_Times.assign( space.points.size(), 0.0 );
}

void BlendPlayer::JumpToValue( float value )
{
	m_Value       = value;
	m_WantedValue = value;
}

void BlendPlayer::Advance( float deltaTime, const AnimationLibrary& library )
{
	if( m_Space.points.empty() )
		return;

	MoveValue( deltaTime );

	m_Phase += static_cast<double>( deltaTime ) * GetStepRate( library );
	m_Phase -= floor( m_Phase );

	for( size_t i = 0; i < m_Times.size(); ++i )
	{
		const BlendPoint&    point = m_Space.points[i];
		const AnimationClip* clip  = library.FindClip( point.clip );
		if( !point.bInStep && clip != nullptr && clip->GetLength() > 0.0 )
		{
			m_Times[i] = fmod( m_Times[i] + static_cast<double>( deltaTime ) * static_cast<double>( point.playSpeed ), clip->GetLength() );
		}
	}
}

void BlendPlayer::GetPose( const AnimationLibrary& library, const SkeletonData& skeletonData, SkeletonPose& outPose ) const
{
	if( m_Space.points.empty() )
	{
		outPose = skeletonData.GetRestPose();
		return;
	}

	const BlendSpace::Mix mix = m_Space.GetMix( m_Value );
	GetPointPose( mix.first, library, skeletonData, outPose );
	if( mix.second != mix.first )
	{
		SkeletonPose second;
		GetPointPose( mix.second, library, skeletonData, second );
		BlendPoses( outPose, second, mix.weight, outPose );
	}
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

double BlendPlayer::GetStepLength( u32 point, const AnimationLibrary& library ) const
{
	const BlendPoint&    blendPoint = m_Space.points[point];
	const AnimationClip* clip       = library.FindClip( blendPoint.clip );
	return blendPoint.bInStep && clip != nullptr && blendPoint.playSpeed > 0.0f ? clip->GetLength() / static_cast<double>( blendPoint.playSpeed ) : 0.0;
}

double BlendPlayer::GetStepRate( const AnimationLibrary& library ) const
{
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

void BlendPlayer::GetPointPose( u32 point, const AnimationLibrary& library, const SkeletonData& skeletonData, SkeletonPose& outPose ) const
{
	const BlendPoint&    blendPoint = m_Space.points[point];
	const AnimationClip* clip       = library.FindClip( blendPoint.clip );
	const double         length     = clip != nullptr ? clip->GetLength() : 0.0;
	SampleClip( clip, blendPoint.bInStep ? m_Phase * length : m_Times[point], skeletonData, outPose );
}
