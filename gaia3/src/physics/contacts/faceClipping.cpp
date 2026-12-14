#include "faceClipping.h"

#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>

#include <vector>

namespace
{
// Note: With the two sides that meet at it, which stay the same while the faces slide on each other
struct ClipCorner
{
	Vec3 position;
	u32  sideBefore = 0;
	u32  sideAfter  = 0;
};

// Note: Sutherland-Hodgman, keeps what is behind the plane
std::vector<ClipCorner> ClipPolygon( const std::vector<ClipCorner>& polygon, const Vec3& onPlane, const Vec3& normal, u32 side )
{
	std::vector<ClipCorner> clipped;
	clipped.reserve( polygon.size() + 1 );
	for( u64 i = 0; i < polygon.size(); ++i )
	{
		const ClipCorner& from         = polygon[i];
		const ClipCorner& to           = polygon[( i + 1 ) % polygon.size()];
		const float       fromDistance = ( from.position - onPlane ).Dot( normal );
		const float       toDistance   = ( to.position - onPlane ).Dot( normal );
		const bool        bFromInside  = fromDistance <= 0.0f;
		const bool        bToInside    = toDistance <= 0.0f;
		if( bFromInside )
		{
			clipped.push_back( from );
		}

		if( bFromInside != bToInside )
		{
			const Vec3 crossing = Lerp( from.position, to.position, fromDistance / ( fromDistance - toDistance ) );
			clipped.push_back( { crossing, bFromInside ? from.sideAfter : side, bFromInside ? side : from.sideAfter } );
		}
	}
	return clipped;
}
} // namespace

void AddFacePoints( const ShapeFace& reference, const ShapeFace& incident, AxisSource source, ContactManifold& outManifold )
{
	const u32               incidentSides = static_cast<u32>( incident.corners.size() );
	std::vector<ClipCorner> polygon;
	polygon.reserve( incidentSides );
	for( u32 i = 0; i < incidentSides; ++i )
	{
		polygon.push_back( { incident.corners[i], ( i + incidentSides - 1 ) % incidentSides, i } );
	}

	// Note: The reference's sides are numbered after the incident's
	for( u32 i = 0; i < reference.corners.size(); ++i )
	{
		const Vec3& corner  = reference.corners[i];
		const Vec3  outward = Cross( reference.GetCorner( i + 1 ) - corner, reference.normal );
		polygon             = ClipPolygon( polygon, corner, outward, incidentSides + i );
	}

	std::vector<ContactPoint> points;
	points.reserve( polygon.size() );
	for( const ClipCorner& corner : polygon )
	{
		const float depth = ( reference.corners[0] - corner.position ).Dot( reference.normal );
		if( depth >= 0.0f )
		{
			const Vec3 middle = corner.position + reference.normal * Scalar( depth * 0.5f );
			points.push_back( { middle, depth, MakeContactFeature( source, reference.index, incident.index, corner.sideBefore, corner.sideAfter ) } );
		}
	}
	outManifold.SetPoints( points );
}

bool AddFacePoints( const Capsule& capsule, const ShapeFace& face, ContactManifold& outManifold )
{
	// Note: Room for rounding, or a point over the edge of two triangles could miss both
	constexpr float kOutside = 1e-4f;
	const Segment&  segment  = capsule.segment;

	float from = 0.0f;
	float to   = 1.0f;
	for( u32 i = 0; i < face.corners.size(); ++i )
	{
		const Vec3& corner  = face.corners[i];
		const Vec3  outward = Normalize( Cross( face.GetCorner( i + 1 ) - corner, face.normal ) );
		const float start   = ( segment.a - corner ).Dot( outward ) - kOutside;
		const float end     = ( segment.b - corner ).Dot( outward ) - kOutside;
		if( start > 0.0f && end > 0.0f )
			return false;

		if( start > 0.0f )
		{
			from = Max( from, start / ( start - end ) );
		}
		else if( end > 0.0f )
		{
			to = Min( to, start / ( start - end ) );
		}
	}
	if( from > to )
		return false;

	outManifold.normal = -face.normal;

	// Note: Only one when both ends are nearly at the same place
	const float ends[2]  = { from, to };
	const u32   endCount = ( to - from ) * segment.GetLength() > capsule.radius * 0.01f ? 2 : 1;
	for( u32 end = 0; end < endCount; ++end )
	{
		const Vec3  point  = segment.GetPoint( ends[end] );
		const float height = ( point - face.corners[0] ).Dot( face.normal );
		if( height <= capsule.radius )
		{
			outManifold.AddPoint( point - face.normal * Scalar( capsule.radius ), point - face.normal * Scalar( height ), MakeContactFeature( AxisSource::SecondFace, 0, face.index, end ) );
		}
	}
	return outManifold.pointCount > 0;
}
