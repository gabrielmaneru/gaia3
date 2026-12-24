#include "satContacts.h"

#include <core/math/geometry/closestPoint.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/contacts/faceClipping.h>

#include <cfloat>
#include <math.h>

namespace
{
// Note: The overlap along the normal, which goes from the first to the second. Negative when there is a gap
float GetDepth( const Polytope& first, const Polytope& second, const Vec3& normal )
{
	return first.GetReach( normal ) + second.GetReach( -normal );
}

// Note: Whether the normal pushes out of the back of a triangle. Pushing straight from the side is allowed, with room for rounding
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

	// Note: When the edges are apart and don't cross, their closest points aren't along the normal, so this isn't their contact
	constexpr float kMaxAside = 0.001f;
	const Vec3      between   = onFirst - onSecond;
	const Vec3      aside     = between - overlap.normal * Scalar( between.Dot( overlap.normal ) );
	if( overlap.depth < 0.0f && aside.LengthSq() > kMaxAside * kMaxAside )
		return;

	const Vec3 middle    = ( onFirst + onSecond ) * Scalar( 0.5f );
	const Vec3 halfDepth = overlap.normal * Scalar( overlap.depth * 0.5f );
	outManifold.AddPoint( middle + halfDepth, middle - halfDepth, { first.GetEdgeFeature( firstEdge ), second.GetEdgeFeature( secondEdge ) } );
}

// Note: Makes the contact points from the least overlap
void MakeManifoldSAT( const Polytope& first, const Polytope& second, const LeastOverlap& overlap, float margin, ContactManifold& outManifold )
{
	outManifold        = ContactManifold();
	outManifold.normal = overlap.normal;
	if( overlap.source == AxisSource::Edges )
	{
		AddEdgePoint( first, second, overlap, outManifold );
		return;
	}

	// Note: The face that gave the normal is the reference. It cuts the other polytope's face that looks back at it
	const bool      bFirstIsReference = overlap.source == AxisSource::FirstFace;
	const Polytope& incident          = bFirstIsReference ? second : first;
	const ShapeFace referenceFace     = bFirstIsReference ? MakeShapeFace( first, overlap.firstIndex ) : MakeShapeFace( second, overlap.secondIndex );
	const ShapeFace incidentFace      = MakeShapeFace( incident, incident.GetFaceToward( -referenceFace.normal ) );
	AddClippedPoints( referenceFace, incidentFace, overlap.source, outManifold, margin );
	if( outManifold.pointCount > 0 || overlap.depth < 0.0f )
		return;

	// Note: When the cut leaves nothing, uses the deepest corner of the incident
	const Vec3 inward = bFirstIsReference ? -overlap.normal : overlap.normal;
	u32        corner = 0;
	for( u32 i = 1; i < incident.vertexCount; ++i )
	{
		corner = incident.vertices[i].Dot( inward ) > incident.vertices[corner].Dot( inward ) ? i : corner;
	}

	const Vec3 deepest     = incident.vertices[corner];
	const Vec3 onReference = deepest - inward * Scalar( overlap.depth );
	if( bFirstIsReference )
	{
		outManifold.AddPoint( onReference, deepest, { ContactFeature::kWhole, corner } );
	}
	else
	{
		outManifold.AddPoint( deepest, onReference, { corner, ContactFeature::kWhole } );
	}
}
} // namespace

bool GetLeastOverlapSAT( const Polytope& first, const Polytope& second, LeastOverlap& outOverlap, float margin )
{
	// Note: The least overlap along the first's face normals
	LeastOverlap firstFace{ AxisSource::FirstFace, Vec3::V_Up, FLT_MAX };
	for( u32 i = 0; i < first.faceCount; ++i )
	{
		const Vec3  normal = first.faces[i].normal;
		const float depth  = GetDepth( first, second, normal );
		if( depth < -margin )
			return false;

		if( depth < firstFace.depth && !IsFromBehind( second, normal ) )
		{
			firstFace.normal     = normal;
			firstFace.depth      = depth;
			firstFace.firstIndex = i;
		}
	}

	// Note: The least overlap along the second's face normals, which look at the first
	LeastOverlap secondFace{ AxisSource::SecondFace, Vec3::V_Up, FLT_MAX };
	for( u32 i = 0; i < second.faceCount; ++i )
	{
		const Vec3  normal = -second.faces[i].normal;
		const float depth  = GetDepth( first, second, normal );
		if( depth < -margin )
			return false;

		if( depth < secondFace.depth )
		{
			secondFace.normal      = normal;
			secondFace.depth       = depth;
			secondFace.secondIndex = i;
		}
	}

	// Note: The least overlap across one edge of each
	LeastOverlap edges{ AxisSource::Edges, Vec3::V_Up, FLT_MAX };
	for( u32 i = 0; i < first.directionCount; ++i )
	{
		for( u32 j = 0; j < second.directionCount; ++j )
		{
			// Note: Parallel edges are skipped, as the faces already cover them
			const Vec3 across = Cross( first.directions[i], second.directions[j] );
			if( across.LengthSq() < eps_6 )
				continue;

			const Vec3 axis = Normalize( across );
			for( u32 side = 0; side < 2; ++side )
			{
				const Vec3  normal = side == 0 ? axis : -axis;
				const float depth  = GetDepth( first, second, normal );
				if( depth < -margin )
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

	// Note: Edges and the second's faces have to win by more than rounding, or a box lying flat would change its contact every step. The room
	// grows with the overlap, or with the gap when they are apart
	constexpr float kRelativeGain = 0.05f;
	constexpr float kGain         = 0.001f;
	outOverlap                    = firstFace;
	if( secondFace.depth < outOverlap.depth - fabsf( outOverlap.depth ) * kRelativeGain - kGain )
	{
		outOverlap = secondFace;
	}
	if( edges.depth < outOverlap.depth - fabsf( outOverlap.depth ) * kRelativeGain - kGain )
	{
		outOverlap = edges;
	}
	return true;
}

bool GetContact_PolytopePolytope( const Polytope& first, const Polytope& second, ContactManifold& outManifold, float margin )
{
	outManifold = ContactManifold();
	LeastOverlap overlap;
	if( !GetLeastOverlapSAT( first, second, overlap, margin ) )
		return false;

	MakeManifoldSAT( first, second, overlap, margin, outManifold );
	return true;
}
