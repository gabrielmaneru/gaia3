#include "contactManifold.h"

#include <core/log.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>

void ContactManifold::AddPoint( const Vec3& onFirst, const Vec3& onSecond, u64 feature )
{
	GAIA_ASSERT( pointCount < kMaxPoints );
	ContactPoint& point = points[pointCount++];
	point.position      = ( onFirst + onSecond ) * Scalar( 0.5f );
	point.depth         = ( onFirst - onSecond ).Dot( normal );
	point.feature       = feature;
}

void ContactManifold::SetPoints( const std::vector<ContactPoint>& candidates )
{
	pointCount = 0;
	if( candidates.size() <= kMaxPoints )
	{
		for( const ContactPoint& candidate : candidates )
		{
			points[pointCount++] = candidate;
		}
		return;
	}

	Vec3  center  = Vec3::V_Zero;
	float deepest = 0.0f;
	for( const ContactPoint& candidate : candidates )
	{
		center += candidate.position * Scalar( 1.0f / static_cast<float>( candidates.size() ) );
		deepest = Max( deepest, candidate.depth );
	}

	auto addHighest = [&]( auto&& getScore, float minScore ) {
		const ContactPoint* highest = nullptr;
		for( const ContactPoint& candidate : candidates )
		{
			const float score = getScore( candidate );
			if( score > minScore )
			{
				highest  = &candidate;
				minScore = score;
			}
		}
		if( highest != nullptr )
		{
			points[pointCount++] = *highest;
		}
	};

	// Note: The outermost of the deepest, as on a flat floor they all are
	constexpr float kSameDepth = 0.001f;
	addHighest( [&]( const ContactPoint& candidate ) { return candidate.depth >= deepest - kSameDepth ? candidate.position.DistanceSq( center ) : -1.0f; }, -1.0f );

	// Note: Then the farthest from it, and from the line through both on each side
	const Vec3 first = points[0].position;
	addHighest( [&]( const ContactPoint& candidate ) { return candidate.position.DistanceSq( first ); }, -1.0f );
	constexpr float kMinSpread = 0.001f;
	const Vec3      side       = NormalizeSafe( Cross( points[1].position - first, normal ) );
	addHighest( [&]( const ContactPoint& candidate ) { return ( candidate.position - first ).Dot( side ); }, kMinSpread );
	addHighest( [&]( const ContactPoint& candidate ) { return -( candidate.position - first ).Dot( side ); }, kMinSpread );
}

float ContactManifold::GetDepth() const
{
	float depth = 0.0f;
	for( u32 i = 0; i < pointCount; ++i )
	{
		depth = Max( depth, points[i].depth );
	}
	return depth;
}
