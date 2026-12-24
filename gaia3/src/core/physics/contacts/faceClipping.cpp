#include "faceClipping.h"

#include <core/math/vectorTransforms.h>

#include <vector>

namespace
{
// Note: A side of either face, named by the feature of the corner where it starts
struct ClipSide
{
	u32  start      = 0;
	bool bReference = false;
};

// Note: A corner and the two sides that meet there. The sides stay the same while the faces slide on each other
struct ClipCorner
{
	Vec3     position;
	ClipSide before;
	ClipSide after;
};

// Note: The Sutherland-Hodgman algorithm, which keeps what is behind the plane. Two corners make an edge, with a single side
std::vector<ClipCorner> ClipPolygon( const std::vector<ClipCorner>& polygon, const Vec3& onPlane, const Vec3& normal, const ClipSide& side )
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
		const bool        bSide        = polygon.size() > 2 || i + 1 < polygon.size();
		if( bFromInside )
		{
			clipped.push_back( from );
		}

		if( bSide && bFromInside != bToInside )
		{
			const Vec3 crossing = Lerp( from.position, to.position, fromDistance / ( fromDistance - toDistance ) );
			clipped.push_back( { crossing, bFromInside ? from.after : side, bFromInside ? side : from.after } );
		}
	}
	return clipped;
}

// Note: A corner is where two sides of the same face meet, or where a side of each face crosses. The faces look at each other, so around
// the incident face the reference's sides go in the opposite order
ContactFeature MakeClipFeature( const ClipCorner& corner, bool bReferenceIsFirst )
{
	u32 reference = ContactFeature::kWhole;
	u32 incident  = ContactFeature::kWhole;
	if( corner.before.bReference )
	{
		reference = corner.before.start;
	}
	else if( corner.after.bReference )
	{
		reference = corner.after.start;
	}

	if( !corner.after.bReference )
	{
		incident = corner.after.start;
	}
	else if( !corner.before.bReference )
	{
		incident = corner.before.start;
	}
	return bReferenceIsFirst ? ContactFeature{ reference, incident } : ContactFeature{ incident, reference };
}
} // namespace

void AddClippedPoints( const ShapeFace& reference, const ShapeFace& incident, AxisSource source, ContactManifold& outManifold, float margin )
{
	const u64               incidentSides = incident.corners.size();
	std::vector<ClipCorner> polygon;
	polygon.reserve( incidentSides );
	for( u64 i = 0; i < incidentSides; ++i )
	{
		const SupportPointInfo& previous = incident.corners[( i + incidentSides - 1 ) % incidentSides];
		const SupportPointInfo& corner   = incident.corners[i];
		polygon.push_back( { corner.point, { previous.feature, false }, { corner.feature, false } } );
	}

	// Note: Some room for rounding, or a point over the edge between two triangles could miss both
	const float outside = incidentSides < 3 ? 1e-4f : 0.0f;
	for( u64 i = 0; i < reference.corners.size(); ++i )
	{
		// Note: An edge is only cut at its two ends
		const SupportPointInfo& corner  = reference.corners[i];
		const Vec3              along   = reference.GetCorner( i + 1 ) - corner.point;
		const Vec3              outward = reference.corners.size() > 2 ? Cross( along, reference.normal ) : -along;
		polygon                         = ClipPolygon( polygon, corner.point + NormalizeSafe( outward ) * Scalar( outside ), outward, { corner.feature, true } );
	}

	// Note: After the cuts, both ends of an edge can be almost at the same place
	constexpr float kSamePoint = 0.001f;
	if( polygon.size() == 2 && polygon[0].position.DistanceSq( polygon[1].position ) < kSamePoint * kSamePoint )
	{
		polygon.pop_back();
	}

	std::vector<ContactPoint> points;
	points.reserve( polygon.size() );
	for( const ClipCorner& corner : polygon )
	{
		const float depth = ( reference.corners[0].point - corner.position ).Dot( reference.normal );
		if( depth >= -margin )
		{
			const Vec3 middle = corner.position + reference.normal * Scalar( depth * 0.5f );
			points.push_back( { middle, depth, MakeClipFeature( corner, source == AxisSource::FirstFace ) } );
		}
	}
	outManifold.SetPoints( points );
}
