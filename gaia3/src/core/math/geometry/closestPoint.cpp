#include "closestPoint.h"

#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>

#include <algorithm>

Vec3 GetClosestPoint( const Segment& segment, const Vec3& point )
{
	const Vec3  along    = segment.b - segment.a;
	const float lengthSq = along.LengthSq();
	if( lengthSq <= eps_12 )
		return segment.a;

	const float t = Clamp( ( point - segment.a ).Dot( along ) / lengthSq, 0.0f, 1.0f );
	return segment.GetPoint( t );
}

Vec3 GetClosestPoint( const Plane& plane, const Vec3& point )
{
	return point - plane.normal * Scalar( plane.GetSignedDistance( point ) );
}

Vec3 GetClosestPoint( const Sphere& sphere, const Vec3& point )
{
	const Vec3  offset   = point - sphere.center;
	const float distance = offset.Length();
	if( distance <= sphere.radius )
		return point;

	return sphere.center + offset * Scalar( sphere.radius / distance );
}

Vec3 GetClosestPoint( const AxisAlignedBox& box, const Vec3& point )
{
	const Vec3 min = box.GetMin();
	const Vec3 max = box.GetMax();
	return Vec3( Clamp( point.x, min.x, max.x ), Clamp( point.y, min.y, max.y ), Clamp( point.z, min.z, max.z ) );
}

Vec3 GetClosestPoint( const OrientedBox& box, const Vec3& point )
{
	// Note: Clamped along the box's own axes, like in an axis aligned box
	const Vec3 offset  = point - box.center;
	Vec3       closest = box.center;
	for( int axis = 0; axis < 3; ++axis )
	{
		const float along = Clamp( offset.Dot( box.axes[axis] ), -box.halfSize[axis], box.halfSize[axis] );
		closest += box.axes[axis] * Scalar( along );
	}
	return closest;
}

Vec3 GetClosestPoint( const Capsule& capsule, const Vec3& point )
{
	return GetClosestPoint( Sphere( GetClosestPoint( capsule.segment, point ), capsule.radius ), point );
}

Vec3 GetClosestPoint( const Triangle& triangle, const Vec3& point )
{
	// Note: The dot products tell which corner or edge is the nearest, or whether it is the face. The order is the one of Ericson's Real-Time
	// Collision Detection, 5.1.5, where each test skips the regions already ruled out
	const Vec3& a  = triangle.a;
	const Vec3& b  = triangle.b;
	const Vec3& c  = triangle.c;
	const Vec3  ab = b - a;
	const Vec3  ac = c - a;

	const Vec3  ap = point - a;
	const float d1 = ab.Dot( ap );
	const float d2 = ac.Dot( ap );
	if( d1 <= 0.0f && d2 <= 0.0f )
		return a;

	const Vec3  bp = point - b;
	const float d3 = ab.Dot( bp );
	const float d4 = ac.Dot( bp );
	if( d3 >= 0.0f && d4 <= d3 )
		return b;

	const float vc = d1 * d4 - d3 * d2;
	if( vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f )
		return a + ab * Scalar( d1 / ( d1 - d3 ) );

	const Vec3  cp = point - c;
	const float d5 = ab.Dot( cp );
	const float d6 = ac.Dot( cp );
	if( d6 >= 0.0f && d5 <= d6 )
		return c;

	const float vb = d5 * d2 - d1 * d6;
	if( vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f )
		return a + ac * Scalar( d2 / ( d2 - d6 ) );

	const float va = d3 * d6 - d5 * d4;
	if( va <= 0.0f && d4 - d3 >= 0.0f && d5 - d6 >= 0.0f )
		return b + ( c - b ) * Scalar( ( d4 - d3 ) / ( ( d4 - d3 ) + ( d5 - d6 ) ) );

	// Note: A triangle whose corners are on a line has no face, so the nearest edge is the answer
	const float normalLengthSq = va + vb + vc;
	if( normalLengthSq <= eps_12 )
	{
		const Vec3 edges[3] = { GetClosestPoint( Segment( a, b ), point ), GetClosestPoint( Segment( b, c ), point ), GetClosestPoint( Segment( c, a ), point ) };
		Vec3       closest  = edges[0];
		for( const Vec3& onEdge : edges )
		{
			if( point.DistanceSq( onEdge ) < point.DistanceSq( closest ) )
			{
				closest = onEdge;
			}
		}
		return closest;
	}
	return a + ab * Scalar( vb / normalLengthSq ) + ac * Scalar( vc / normalLengthSq );
}

void GetClosestPoints( const Segment& first, const Segment& second, Vec3& outOnFirst, Vec3& outOnSecond )
{
	// Note: The closest points are joined by a line at right angles to both segments. Solves s, along the first, then t, along the second.
	// When t is out of 0..1, clamps it and solves s again (Ericson 5.1.9)
	const Vec3  d1 = first.b - first.a;
	const Vec3  d2 = second.b - second.a;
	const Vec3  r  = first.a - second.a;
	const float a  = d1.LengthSq();
	const float e  = d2.LengthSq();
	const float f  = d2.Dot( r );

	float s = 0.0f;
	float t = 0.0f;
	if( a <= eps_12 && e <= eps_12 )
	{
		// Note: Both are points
	}
	else if( a <= eps_12 )
	{
		t = Clamp( f / e, 0.0f, 1.0f );
	}
	else
	{
		const float c = d1.Dot( r );
		if( e <= eps_12 )
		{
			s = Clamp( -c / a, 0.0f, 1.0f );
		}
		else
		{
			// Note: Parallel segments work with any s, so it uses 0
			const float b     = d1.Dot( d2 );
			const float denom = a * e - b * b;
			if( denom > eps_6 * a * e )
			{
				s = Clamp( ( b * f - c * e ) / denom, 0.0f, 1.0f );
			}

			t = ( b * s + f ) / e;
			if( t < 0.0f )
			{
				t = 0.0f;
				s = Clamp( -c / a, 0.0f, 1.0f );
			}
			else if( t > 1.0f )
			{
				t = 1.0f;
				s = Clamp( ( b - c ) / a, 0.0f, 1.0f );
			}
		}
	}

	outOnFirst  = first.GetPoint( s );
	outOnSecond = second.GetPoint( t );
}

void GetClosestPoints( const Segment& segment, const Triangle& triangle, Vec3& outOnSegment, Vec3& outOnTriangle )
{
	// Note: Where the segment goes through the face, the crossing point is on both
	const Vec3 normal = triangle.GetNormal();
	if( normal != Vec3::V_Zero )
	{
		const float fromA = normal.Dot( segment.a - triangle.a );
		const float fromB = normal.Dot( segment.b - triangle.a );
		if( fromA * fromB <= 0.0f && fromA != fromB )
		{
			const Vec3 crossing = segment.GetPoint( fromA / ( fromA - fromB ) );
			if( crossing.DistanceSq( GetClosestPoint( triangle, crossing ) ) <= eps_12 )
			{
				outOnSegment  = crossing;
				outOnTriangle = crossing;
				return;
			}
		}
	}

	// Note: Otherwise the closest point is an end of the segment, or it is between the segment and an edge
	outOnSegment     = segment.a;
	outOnTriangle    = GetClosestPoint( triangle, segment.a );
	float distanceSq = outOnSegment.DistanceSq( outOnTriangle );
	auto  keep       = [&]( const Vec3& onSegment, const Vec3& onTriangle ) {
		const float candidateSq = onSegment.DistanceSq( onTriangle );
		if( candidateSq < distanceSq )
		{
			distanceSq    = candidateSq;
			outOnSegment  = onSegment;
			outOnTriangle = onTriangle;
		}
	};

	keep( segment.b, GetClosestPoint( triangle, segment.b ) );
	const Segment edges[3] = { Segment( triangle.a, triangle.b ), Segment( triangle.b, triangle.c ), Segment( triangle.c, triangle.a ) };
	for( const Segment& edge : edges )
	{
		Vec3 onSegment;
		Vec3 onEdge;
		GetClosestPoints( segment, edge, onSegment, onEdge );
		keep( onSegment, onEdge );
	}
}

void GetClosestPoints( const Segment& segment, const AxisAlignedBox& box, Vec3& outOnSegment, Vec3& outOnBox )
{
	GetClosestPoints( segment, OrientedBox( box.center, Matrix33(), box.halfSize ), outOnSegment, outOnBox );
}

void GetClosestPoints( const Segment& segment, const OrientedBox& box, Vec3& outOnSegment, Vec3& outOnBox )
{
	// Note: In the box's space, the squared distance at t along the segment is the sum of how far the point is past each face. It only
	// changes shape where the segment crosses the plane of a face, so between two crossings it is a single quadratic in t. The nearest
	// point is the lowest of all those pieces
	const Matrix33 toBox    = Transpose( box.axes );
	const Vec3     start    = toBox * ( segment.a - box.center );
	const Vec3     along    = toBox * ( segment.b - segment.a );
	const Vec3&    halfSize = box.halfSize;

	float times[8] = { 0.0f, 1.0f };
	int   count    = 2;
	for( int axis = 0; axis < 3; ++axis )
	{
		if( along[axis] == 0.0f )
			continue;

		for( const float face : { -halfSize[axis], halfSize[axis] } )
		{
			const float t = ( face - start[axis] ) / along[axis];
			if( t > 0.0f && t < 1.0f )
			{
				times[count++] = t;
			}
		}
	}
	std::sort( times, times + count );

	auto getDistanceSq = [&]( float t ) {
		const Vec3 point = start + along * Scalar( t );
		const Vec3 inBox( Clamp( point.x, -halfSize.x, halfSize.x ), Clamp( point.y, -halfSize.y, halfSize.y ), Clamp( point.z, -halfSize.z, halfSize.z ) );
		return point.DistanceSq( inBox );
	};

	float bestT          = 0.0f;
	float bestDistanceSq = getDistanceSq( 0.0f );
	for( int i = 0; i + 1 < count; ++i )
	{
		const float from   = times[i];
		const float to     = times[i + 1];
		const float middle = ( from + to ) * 0.5f;

		// Note: The piece is a t^2 + 2 b t + c, for the faces that its middle is past
		float a = 0.0f;
		float b = 0.0f;
		for( int axis = 0; axis < 3; ++axis )
		{
			const float at = start[axis] + along[axis] * middle;
			if( at >= -halfSize[axis] && at <= halfSize[axis] )
				continue;

			const float face = at > halfSize[axis] ? halfSize[axis] : -halfSize[axis];
			a += along[axis] * along[axis];
			b += along[axis] * ( start[axis] - face );
		}

		const float t          = a > 0.0f ? Clamp( -b / a, from, to ) : from;
		const float distanceSq = getDistanceSq( t );
		if( distanceSq < bestDistanceSq )
		{
			bestT          = t;
			bestDistanceSq = distanceSq;
		}
	}

	outOnSegment = segment.GetPoint( bestT );
	outOnBox     = GetClosestPoint( box, outOnSegment );
}
