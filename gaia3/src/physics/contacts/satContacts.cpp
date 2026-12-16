#include "satContacts.h"

#include <math/geometry/closestPoint.h>
#include <math/mathDefines.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/contacts/faceClipping.h>

#include <cfloat>

namespace
{
// Note: How much they overlap along the normal, from the first to the second. Negative when it has them apart
float GetDepth( const Polytope& first, const Polytope& second, const Vec3& normal )
{
	return first.GetReach( normal ) + second.GetReach( -normal );
}

// Note: Into the back of a triangle, with some room for what comes straight from the side
bool IsFromBehind( const Polytope& second, const Vec3& normal )
{
	constexpr float kBehindCos = 0.05f;
	return second.bOneSided && normal.Dot( second.faces[0].normal ) > kBehindCos;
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

// Note: Where they touch, from their least overlap
void MakeManifoldSAT( const Polytope& first, const Polytope& second, const LeastOverlap& overlap, ContactManifold& outManifold )
{
	outManifold        = ContactManifold();
	outManifold.normal = overlap.normal;
	if( overlap.source == AxisSource::Edges )
	{
		AddEdgePoint( first, second, overlap, outManifold );
		return;
	}

	// Note: The reference is the one whose face gave the normal, and cuts the face of the other that looks back at it
	const bool      bFirstIsReference = overlap.source == AxisSource::FirstFace;
	const Polytope& incident          = bFirstIsReference ? second : first;
	const ShapeFace referenceFace     = bFirstIsReference ? MakeShapeFace( first, overlap.firstIndex ) : MakeShapeFace( second, overlap.secondIndex );
	const ShapeFace incidentFace      = MakeShapeFace( incident, incident.GetFaceToward( -referenceFace.normal ) );
	AddFacePoints( referenceFace, incidentFace, overlap.source, outManifold );
	if( outManifold.pointCount > 0 )
		return;

	// Note: Nothing is left of the incident's face, so its deepest corner
	const Vec3 inward  = bFirstIsReference ? -overlap.normal : overlap.normal;
	Vec3       deepest = incident.vertices[0];
	for( u32 i = 1; i < incident.vertexCount; ++i )
	{
		deepest = incident.vertices[i].Dot( inward ) > deepest.Dot( inward ) ? incident.vertices[i] : deepest;
	}

	const Vec3 onReference = deepest - inward * Scalar( overlap.depth );
	const u64  feature     = MakeContactFeature( overlap.source, overlap.firstIndex, overlap.secondIndex );
	outManifold.AddPoint( bFirstIsReference ? onReference : deepest, bFirstIsReference ? deepest : onReference, feature );
}
} // namespace

bool GetLeastOverlapSAT( const Polytope& first, const Polytope& second, LeastOverlap& outOverlap )
{
	// Note: The least of the first's faces
	LeastOverlap firstFace{ AxisSource::FirstFace, Vec3::V_Up, FLT_MAX };
	for( u32 i = 0; i < first.faceCount; ++i )
	{
		const Vec3  normal = first.faces[i].normal;
		const float depth  = GetDepth( first, second, normal );
		if( depth < 0.0f )
			return false;

		if( depth < firstFace.depth && !IsFromBehind( second, normal ) )
		{
			firstFace.normal     = normal;
			firstFace.depth      = depth;
			firstFace.firstIndex = i;
		}
	}

	// Note: The least of the second's, which look at the first
	LeastOverlap secondFace{ AxisSource::SecondFace, Vec3::V_Up, FLT_MAX };
	for( u32 i = 0; i < second.faceCount; ++i )
	{
		const Vec3  normal = -second.faces[i].normal;
		const float depth  = GetDepth( first, second, normal );
		if( depth < 0.0f )
			return false;

		if( depth < secondFace.depth )
		{
			secondFace.normal      = normal;
			secondFace.depth       = depth;
			secondFace.secondIndex = i;
		}
	}

	// Note: The least across an edge of each one
	LeastOverlap edges{ AxisSource::Edges, Vec3::V_Up, FLT_MAX };
	for( u32 i = 0; i < first.directionCount; ++i )
	{
		for( u32 j = 0; j < second.directionCount; ++j )
		{
			// Note: The faces already cover parallel edges
			const Vec3 across = Cross( first.directions[i], second.directions[j] );
			if( across.LengthSq() < eps_6 )
				continue;

			const Vec3 axis = Normalize( across );
			for( u32 side = 0; side < 2; ++side )
			{
				const Vec3  normal = side == 0 ? axis : -axis;
				const float depth  = GetDepth( first, second, normal );
				if( depth < 0.0f )
					return false;

				if( depth < edges.depth && !IsFromBehind( second, normal ) )
				{
					edges.normal      = normal;
					edges.depth       = depth;
					edges.firstIndex  = i;
					edges.secondIndex = j;
				}
			}
		}
	}

	// Note: Another kind has to win by more than rounding, or a box lying flat would change between them every step
	constexpr float kRelativeGain = 0.95f;
	constexpr float kGain         = 0.001f;
	outOverlap                    = firstFace;
	if( secondFace.depth < outOverlap.depth * kRelativeGain - kGain )
	{
		outOverlap = secondFace;
	}
	if( edges.depth < outOverlap.depth * kRelativeGain - kGain )
	{
		outOverlap = edges;
	}
	return true;
}

bool GetContact_PolytopePolytope( const Polytope& first, const Polytope& second, ContactManifold& outManifold )
{
	outManifold = ContactManifold();
	LeastOverlap overlap;
	if( !GetLeastOverlapSAT( first, second, overlap ) )
		return false;

	MakeManifoldSAT( first, second, overlap, outManifold );
	return true;
}
