#include "triangleCollider.h"

#include <core/math/mathHelpers.h>

namespace
{
// Note: For its 3 corners, then its 3 edges, and the last one for all of it
constexpr u32 kFeatureBits  = 3;
constexpr u32 kWholeFeature = ( 1u << kFeatureBits ) - 1;
} // namespace

TriangleCollider::TriangleCollider( const Triangle& triangle )
    : m_Triangle( triangle )
{
}

u32 TriangleCollider::MakeSurfaceFeature( u32 number, u32 feature )
{
	return number << kFeatureBits | Min( feature, kWholeFeature );
}

u32 TriangleCollider::GetSurfaceTriangle( u32 surfaceFeature )
{
	return surfaceFeature >> kFeatureBits;
}

void TriangleCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	const float a = m_Triangle.a.Dot( direction );
	const float b = m_Triangle.b.Dot( direction );
	const float c = m_Triangle.c.Dot( direction );
	if( a >= b && a >= c )
	{
		outSupport = { m_Triangle.a, 0 };
	}
	else if( b >= c )
	{
		outSupport = { m_Triangle.b, 1 };
	}
	else
	{
		outSupport = { m_Triangle.c, 2 };
	}
}

Vec3 TriangleCollider::GetCentroid() const
{
	return ( m_Triangle.a + m_Triangle.b + m_Triangle.c ) * Scalar( 1.0f / 3.0f );
}

bool TriangleCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, m_Triangle, outHit ) && outHit.distance <= maxDistance;
}
