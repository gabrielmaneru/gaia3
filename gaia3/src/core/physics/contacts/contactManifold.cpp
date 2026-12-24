#include "contactManifold.h"

#include <core/editor/debugDraw.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <algorithm>
#include <cfloat>
#include <utility>

namespace
{
bool HasPoint( const std::vector<ContactPoint>& points, const Vec3& position )
{
	constexpr float kSamePoint = 0.001f;
	for( const ContactPoint& point : points )
	{
		if( point.position.DistanceSq( position ) < kSamePoint * kSamePoint )
			return true;
	}
	return false;
}
} // namespace

bool ContactFeature::operator<( const ContactFeature& rhs ) const
{
	if( firstShape != rhs.firstShape )
		return firstShape < rhs.firstShape;
	if( first != rhs.first )
		return first < rhs.first;
	if( secondShape != rhs.secondShape )
		return secondShape < rhs.secondShape;

	return second < rhs.second;
}

void ContactManifold::AddPoint( const Vec3& onFirst, const Vec3& onSecond, const ContactFeature& feature )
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
	// Note: Points this close to touching also hold the body, as rounding leaves some of them slightly apart
	constexpr float           kNear = 0.002f;
	std::vector<ContactPoint> touching;
	std::vector<ContactPoint> apart;
	for( const ContactPoint& candidate : candidates )
	{
		( candidate.depth >= -kNear ? touching : apart ).push_back( candidate );
	}
	if( candidates.size() <= kMaxPoints || touching.empty() || touching.size() > kMaxPoints )
	{
		SetSpreadPoints( touching.empty() ? apart : touching );
		return;
	}

	std::sort( apart.begin(), apart.end(), []( const ContactPoint& a, const ContactPoint& b ) { return a.depth > b.depth; } );
	for( const ContactPoint& point : touching )
	{
		points[pointCount++] = point;
	}
	for( u64 i = 0; pointCount < kMaxPoints; ++i )
	{
		points[pointCount++] = apart[i];
	}
}

void ContactManifold::SetSpreadPoints( const std::vector<ContactPoint>& candidates )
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
	float deepest = -FLT_MAX;
	for( const ContactPoint& candidate : candidates )
	{
		center += candidate.position * Scalar( 1.0f / static_cast<float>( candidates.size() ) );
		deepest = Max( deepest, candidate.depth );
	}

	// Note: The first point is the outermost of the deepest ones, as on a flat floor all are as deep. If several are as far out, always
	// the same one, so it doesn't change between steps
	constexpr float     kSameDepth    = 0.001f;
	constexpr float     kSameDistance = 1e-5f;
	const ContactPoint* outermost     = nullptr;
	float               farthestSq    = -1.0f;
	for( const ContactPoint& candidate : candidates )
	{
		const float distanceSq = candidate.position.DistanceSq( center );
		const bool  bFarther   = distanceSq > farthestSq + kSameDistance || ( distanceSq > farthestSq - kSameDistance && candidate.feature < outermost->feature );
		if( candidate.depth >= deepest - kSameDepth && ( outermost == nullptr || bFarther ) )
		{
			outermost  = &candidate;
			farthestSq = Max( farthestSq, distanceSq );
		}
	}
	points[pointCount++] = *outermost;

	// Note: The second point is the farthest from the first
	const Vec3          first    = outermost->position;
	const ContactPoint* farthest = &candidates[0];
	for( const ContactPoint& candidate : candidates )
	{
		farthest = candidate.position.DistanceSq( first ) > farthest->position.DistanceSq( first ) ? &candidate : farthest;
	}
	points[pointCount++] = *farthest;

	// Note: The last two are the farthest from the line between those, one on each side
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

void ContactManifold::Flip()
{
	normal = -normal;
	for( u32 i = 0; i < pointCount; ++i )
	{
		std::swap( points[i].feature.first, points[i].feature.second );
		std::swap( points[i].feature.firstShape, points[i].feature.secondShape );
	}
}

ContactManifold ContactManifold::Transformed( const RigidTransform& transform ) const
{
	ContactManifold transformed = *this;
	transformed.normal          = TransformDirection( transform, normal );
	for( u32 i = 0; i < pointCount; ++i )
	{
		transformed.points[i].position = TransformPoint( transform, points[i].position );
	}
	return transformed;
}

float ContactManifold::GetDepth() const
{
	if( pointCount == 0 )
		return 0.0f;

	float depth = points[0].depth;
	for( u32 i = 1; i < pointCount; ++i )
	{
		depth = Max( depth, points[i].depth );
	}
	return depth;
}

void ContactManifold::Editor_DebugDraw() const
{
	constexpr float kArrowLength = 0.5f;
	constexpr float kPointRadius = 0.03f;
	constexpr float kApartAlpha  = 0.3f;
	for( u32 i = 0; i < pointCount; ++i )
	{
		const ContactPoint& point     = points[i];
		const Vec3          halfDepth = normal * Scalar( point.depth * 0.5f );
		const float         alpha     = point.depth >= 0.0f ? 1.0f : kApartAlpha;
		debugDraw::DrawRay( Ray( point.position + halfDepth, normal ), kArrowLength, Color::V_Yellow.WithAlpha( alpha ), false );
		debugDraw::DrawLine( point.position - halfDepth, point.position + halfDepth, Color::V_Red.WithAlpha( alpha ), false );
		debugDraw::DrawSphere( Sphere( point.position, kPointRadius ), Color::V_Yellow.WithAlpha( alpha ), false );
	}
}

void AddMergedManifolds( const std::vector<ContactManifold>& manifolds, const std::vector<bool>& bCounted, std::vector<ContactManifold>& outManifolds )
{
	std::vector<bool> bMerged( manifolds.size(), false );
	for( u64 i = 0; i < manifolds.size(); ++i )
	{
		if( bMerged[i] || !bCounted[i] )
			continue;

		ContactManifold           merged = manifolds[i];
		std::vector<ContactPoint> points;
		for( u64 j = i; j < manifolds.size(); ++j )
		{
			const ContactManifold& manifold = manifolds[j];
			if( bMerged[j] || manifold.normal.Dot( merged.normal ) < ContactManifold::kSameNormalCos )
				continue;

			bMerged[j] = true;
			for( u32 k = 0; k < manifold.pointCount; ++k )
			{
				if( !HasPoint( points, manifold.points[k].position ) )
				{
					points.push_back( manifold.points[k] );
				}
			}
		}
		merged.SetPoints( points );
		outManifolds.push_back( merged );
	}
}
