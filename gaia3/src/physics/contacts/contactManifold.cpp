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

	// Note: The outermost of the deepest, as on a flat floor they all are
	constexpr float     kSameDepth = 0.001f;
	const ContactPoint* outermost  = &candidates[0];
	float               farthestSq = -1.0f;
	for( const ContactPoint& candidate : candidates )
	{
		const float distanceSq = candidate.position.DistanceSq( center );
		if( candidate.depth >= deepest - kSameDepth && distanceSq > farthestSq )
		{
			outermost  = &candidate;
			farthestSq = distanceSq;
		}
	}
	points[pointCount++] = *outermost;

	// Note: Then the farthest from it
	const Vec3          first    = outermost->position;
	const ContactPoint* farthest = &candidates[0];
	for( const ContactPoint& candidate : candidates )
	{
		farthest = candidate.position.DistanceSq( first ) > farthest->position.DistanceSq( first ) ? &candidate : farthest;
	}
	points[pointCount++] = *farthest;

	// Note: And the farthest from the line through both, on each side
	constexpr float     kMinSpread  = 0.001f;
	const Vec3          side        = NormalizeSafe( Cross( farthest->position - first, normal ) );
	const ContactPoint* left        = nullptr;
	const ContactPoint* right       = nullptr;
	float               leftSpread  = kMinSpread;
	float               rightSpread = kMinSpread;
	for( const ContactPoint& candidate : candidates )
	{
		const float spread = ( candidate.position - first ).Dot( side );
		if( spread > leftSpread )
		{
			left       = &candidate;
			leftSpread = spread;
		}
		if( -spread > rightSpread )
		{
			right       = &candidate;
			rightSpread = -spread;
		}
	}
	if( left != nullptr )
	{
		points[pointCount++] = *left;
	}
	if( right != nullptr )
	{
		points[pointCount++] = *right;
	}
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
