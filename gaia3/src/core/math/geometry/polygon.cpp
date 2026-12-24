#include "polygon.h"

#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>

#include <cmath>

float GetDistanceToSegmentSq( const Vec2& point, const Vec2& a, const Vec2& b )
{
	const Vec2  segment  = b - a;
	const float lengthSq = segment.LengthSq();
	const float along    = lengthSq > 0.0f ? Clamp( Dot( point - a, segment ) / lengthSq, 0.0f, 1.0f ) : 0.0f;
	const Vec2  closest  = a + segment * Scalar( along );
	return ( point - closest ).LengthSq();
}

float GetDistanceToSegmentSq( const Vec3& point, const Vec3& a, const Vec3& b )
{
	const Vec3  segment  = b - a;
	const float lengthSq = segment.LengthSq();
	const float along    = lengthSq > 0.0f ? Clamp( Dot( point - a, segment ) / lengthSq, 0.0f, 1.0f ) : 0.0f;
	const Vec3  closest  = a + segment * Scalar( along );
	return ( point - closest ).LengthSq();
}

bool GetBarycentric( const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& point, Vec3& outWeights )
{
	const Vec2  ab        = b - a;
	const Vec2  ac        = c - a;
	const Vec2  ap        = point - a;
	const float twiceArea = ab.x * ac.y - ab.y * ac.x;
	if( fabsf( twiceArea ) < eps_12 )
		return false;

	const float weightB = ( ap.x * ac.y - ap.y * ac.x ) / twiceArea;
	const float weightC = ( ab.x * ap.y - ab.y * ap.x ) / twiceArea;
	outWeights          = Vec3( 1.0f - weightB - weightC, weightB, weightC );
	return true;
}

Vec3 GetPolygonNormal( const std::vector<Vec3>& points )
{
	Vec3 normal = Vec3::V_Zero;
	for( u64 i = 0; i < points.size(); ++i )
	{
		const Vec3& current = points[i];
		const Vec3& next    = points[( i + 1 ) % points.size()];
		normal.x += ( current.y - next.y ) * ( current.z + next.z );
		normal.y += ( current.z - next.z ) * ( current.x + next.x );
		normal.z += ( current.x - next.x ) * ( current.y + next.y );
	}
	return NormalizeSafe( normal );
}

float GetCornerAngle( const Vec3& previous, const Vec3& corner, const Vec3& next )
{
	const Vec3 toPrevious = NormalizeSafe( previous - corner );
	const Vec3 toNext     = NormalizeSafe( next - corner );
	return acosf( Clamp( Dot( toPrevious, toNext ), -1.0f, 1.0f ) );
}

Vec3 GetCentroid( const std::vector<Vec3>& points )
{
	if( points.empty() )
		return Vec3::V_Zero;

	Vec3 sum = Vec3::V_Zero;
	for( const Vec3& point : points )
	{
		sum += point;
	}
	return sum * Scalar( 1.0f / static_cast<float>( points.size() ) );
}

bool IsConvexPolygon( const std::vector<Vec3>& points, const Vec3& normal )
{
	if( points.size() < 3 )
		return false;

	for( u64 i = 0; i < points.size(); ++i )
	{
		const Vec3& previous = points[( i + points.size() - 1 ) % points.size()];
		const Vec3& current  = points[i];
		const Vec3& next     = points[( i + 1 ) % points.size()];
		if( Dot( Cross( current - previous, next - current ), normal ) < -eps_6 )
			return false;
	}
	return true;
}

bool GetPlanarCoordinates( const Vec3& origin, const Vec3& edge1, const Vec3& edge2, const Vec3& point, Vec2& outCoordinates )
{
	// Note: Solves the weights of both edges from the dot products of the point with them, a 2x2 system
	const float dot11 = Dot( edge1, edge1 );
	const float dot12 = Dot( edge1, edge2 );
	const float dot22 = Dot( edge2, edge2 );
	const float det   = dot11 * dot22 - dot12 * dot12;
	if( det <= eps_6 * dot11 * dot22 )
		return false;

	const Vec3  offset = point - origin;
	const float along1 = Dot( offset, edge1 );
	const float along2 = Dot( offset, edge2 );
	outCoordinates     = Vec2( ( along1 * dot22 - along2 * dot12 ) / det, ( along2 * dot11 - along1 * dot12 ) / det );
	return true;
}
