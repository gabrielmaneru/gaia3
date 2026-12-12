#include "satContacts.h"

#include <math/geometry/closestPoint.h>
#include <math/mathDefines.h>
#include <math/vectorTransforms.h>

#include <cfloat>
#include <vector>

namespace
{
// Note: False when they are apart along the normal. Otherwise keeps it if they overlap less there
bool TestAxis( const Polytope& first, const Polytope& second, const LeastOverlap& axis, LeastOverlap& inOutOverlap )
{
	const float depth = first.GetReach( axis.normal ) + second.GetReach( -axis.normal );
	if( depth < 0.0f )
		return false;

	// Note: From behind it, with some room for what comes straight from the side
	constexpr float kBehindCos = 0.05f;
	if( second.bOneSided && axis.normal.Dot( second.faces[0].normal ) > kBehindCos )
		return true;

	// Note: By more than rounding between sources, or a box lying flat would change between them every step
	constexpr float kRelativeGain = 0.95f;
	constexpr float kGain         = 0.001f;
	const float     toBeat        = axis.source == inOutOverlap.source ? inOutOverlap.depth : inOutOverlap.depth * kRelativeGain - kGain;
	if( depth < toBeat )
	{
		inOutOverlap       = axis;
		inOutOverlap.depth = depth;
	}
	return true;
}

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

// Note: The reference is the one whose face gave the normal. The incident's face that looks back at it is cut to its
// sides, and the corners left below it are the points. May leave none
void AddFacePoints( const Polytope& first, const Polytope& second, const LeastOverlap& overlap, ContactManifold& outManifold )
{
	const bool            bFirstIsReference = overlap.source == AxisSource::FirstFace;
	const Polytope&       reference         = bFirstIsReference ? first : second;
	const Polytope&       incident          = bFirstIsReference ? second : first;
	const u32             referenceIndex    = bFirstIsReference ? overlap.firstIndex : overlap.secondIndex;
	const Polytope::Face& referenceFace     = reference.faces[referenceIndex];
	const u32             incidentIndex     = incident.GetFaceToward( -referenceFace.normal );
	const Polytope::Face& incidentFace      = incident.faces[incidentIndex];

	std::vector<ClipCorner> polygon;
	for( u32 i = 0; i < incidentFace.cornerCount; ++i )
	{
		polygon.push_back( { incident.GetCorner( incidentFace, i ), ( i + incidentFace.cornerCount - 1 ) % incidentFace.cornerCount, i } );
	}

	// Note: The reference's sides are numbered after the incident's
	constexpr u32 kFirstReferenceSide = 4;
	for( u32 i = 0; i < referenceFace.cornerCount; ++i )
	{
		const Vec3& corner  = reference.GetCorner( referenceFace, i );
		const Vec3  outward = Cross( reference.GetCorner( referenceFace, i + 1 ) - corner, referenceFace.normal );
		polygon             = ClipPolygon( polygon, corner, outward, kFirstReferenceSide + i );
	}

	std::vector<ContactPoint> points;
	for( const ClipCorner& corner : polygon )
	{
		const float depth = ( reference.GetCorner( referenceFace, 0 ) - corner.position ).Dot( referenceFace.normal );
		if( depth >= 0.0f )
		{
			const Vec3 middle = corner.position + referenceFace.normal * Scalar( depth * 0.5f );
			points.push_back( { middle, depth, MakeContactFeature( overlap.source, referenceIndex, incidentIndex, corner.sideBefore, corner.sideAfter ) } );
		}
	}
	outManifold.SetPoints( points );
}

// Note: When nothing is left of the incident's face, its deepest corner
void AddDeepestCorner( const Polytope& first, const Polytope& second, const LeastOverlap& overlap, ContactManifold& outManifold )
{
	const bool      bFirstIsReference = overlap.source == AxisSource::FirstFace;
	const Polytope& incident          = bFirstIsReference ? second : first;
	const Vec3      inward            = bFirstIsReference ? -overlap.normal : overlap.normal;

	Vec3 deepest = incident.vertices[0];
	for( u32 i = 1; i < incident.vertexCount; ++i )
	{
		deepest = incident.vertices[i].Dot( inward ) > deepest.Dot( inward ) ? incident.vertices[i] : deepest;
	}

	const Vec3 onReference = deepest - inward * Scalar( overlap.depth );
	const u64  feature     = MakeContactFeature( overlap.source, overlap.firstIndex, overlap.secondIndex );
	outManifold.AddPoint( bFirstIsReference ? onReference : deepest, bFirstIsReference ? deepest : onReference, feature );
}

Segment GetFarthestEdge( const Polytope& polytope, u32 direction, const Vec3& along, u32& outEdge )
{
	Segment farthest;
	float   farthestReach = -FLT_MAX;
	for( u32 i = 0; i < polytope.edgeCount; ++i )
	{
		const Polytope::Edge& edge = polytope.edges[i];
		const Segment         segment( polytope.vertices[edge.from], polytope.vertices[edge.to] );
		const float           reach = ( segment.a + segment.b ).Dot( along );
		if( edge.direction == direction && reach > farthestReach )
		{
			farthest      = segment;
			farthestReach = reach;
			outEdge       = i;
		}
	}
	return farthest;
}

// Note: Where the two edges cross
void AddEdgePoint( const Polytope& first, const Polytope& second, const LeastOverlap& overlap, ContactManifold& outManifold )
{
	u32           firstEdge     = 0;
	u32           secondEdge    = 0;
	const Segment firstSegment  = GetFarthestEdge( first, overlap.firstIndex, overlap.normal, firstEdge );
	const Segment secondSegment = GetFarthestEdge( second, overlap.secondIndex, -overlap.normal, secondEdge );

	Vec3 onFirst;
	Vec3 onSecond;
	GetClosestPoints( firstSegment, secondSegment, onFirst, onSecond );

	const Vec3 middle    = ( onFirst + onSecond ) * Scalar( 0.5f );
	const Vec3 halfDepth = overlap.normal * Scalar( overlap.depth * 0.5f );
	outManifold.AddPoint( middle + halfDepth, middle - halfDepth, MakeContactFeature( AxisSource::Edges, firstEdge, secondEdge ) );
}
} // namespace

bool GetSatContact( const Polytope& first, const Polytope& second, ContactManifold& outManifold )
{
	outManifold = ContactManifold();
	LeastOverlap overlap;
	if( !GetLeastOverlap( first, second, overlap ) )
		return false;

	MakeManifold( first, second, overlap, outManifold );
	return true;
}

bool GetSatFaceContact( const Polytope& first, const Polytope& second, ContactManifold& outManifold )
{
	const LeastOverlap overlap = GetFaceOverlap( first, second );
	outManifold                = ContactManifold();
	outManifold.normal         = overlap.normal;
	AddFacePoints( first, second, overlap, outManifold );
	return outManifold.pointCount > 0;
}

bool GetLeastOverlap( const Polytope& first, const Polytope& second, LeastOverlap& outOverlap )
{
	outOverlap       = LeastOverlap();
	outOverlap.depth = FLT_MAX;

	for( u32 i = 0; i < first.faceCount; ++i )
	{
		if( !TestAxis( first, second, { AxisSource::FirstFace, first.faces[i].normal, 0.0f, i, 0 }, outOverlap ) )
			return false;
	}

	for( u32 i = 0; i < second.faceCount; ++i )
	{
		if( !TestAxis( first, second, { AxisSource::SecondFace, -second.faces[i].normal, 0.0f, 0, i }, outOverlap ) )
			return false;
	}

	for( u32 i = 0; i < first.directionCount; ++i )
	{
		for( u32 j = 0; j < second.directionCount; ++j )
		{
			// Note: The faces already cover parallel edges
			const Vec3 across = Cross( first.directions[i], second.directions[j] );
			if( across.LengthSq() < eps_6 )
				continue;

			const Vec3 normal = Normalize( across );
			if( !TestAxis( first, second, { AxisSource::Edges, normal, 0.0f, i, j }, outOverlap ) || !TestAxis( first, second, { AxisSource::Edges, -normal, 0.0f, i, j }, outOverlap ) )
				return false;
		}
	}
	return true;
}

void MakeManifold( const Polytope& first, const Polytope& second, const LeastOverlap& overlap, ContactManifold& outManifold )
{
	outManifold        = ContactManifold();
	outManifold.normal = overlap.normal;
	if( overlap.source == AxisSource::Edges )
	{
		AddEdgePoint( first, second, overlap, outManifold );
		return;
	}

	AddFacePoints( first, second, overlap, outManifold );
	if( outManifold.pointCount == 0 )
	{
		AddDeepestCorner( first, second, overlap, outManifold );
	}
}

LeastOverlap GetFaceOverlap( const Polytope& first, const Polytope& second )
{
	const Vec3 normal = -second.faces[0].normal;
	return LeastOverlap{ AxisSource::SecondFace, normal, first.GetReach( normal ) + second.GetReach( -normal ), 0, 0 };
}

u64 MakeContactFeature( AxisSource source, u32 first, u32 second, u32 sideBefore, u32 sideAfter )
{
	return static_cast<u64>( source ) | static_cast<u64>( first ) << 2 | static_cast<u64>( second ) << 6 | static_cast<u64>( sideBefore ) << 10 | static_cast<u64>( sideAfter ) << 14;
}
