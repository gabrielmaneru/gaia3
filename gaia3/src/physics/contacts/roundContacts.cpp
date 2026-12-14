#include "roundContacts.h"

#include <math/geometry/closestPoint.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/contacts/faceClipping.h>
#include <physics/contacts/satContacts.h>
#include <physics/shapes/polytope.h>

#include <cfloat>

namespace
{
// Note: Closer than this, two points give no direction to trust
constexpr float kMinDistance = 1e-4f;

Vec3 GetPerpendicular( const Vec3& direction )
{
	Vec3 x;
	Vec3 z;
	GetPerpendicularAxes( direction, x, z );
	return x;
}

u32 GetNearestFace( const Polytope& solid, const Vec3& inside )
{
	u32   nearest      = 0;
	float nearestDepth = FLT_MAX;
	for( u32 i = 0; i < solid.faceCount; ++i )
	{
		const Polytope::Face& face  = solid.faces[i];
		const float           depth = ( solid.GetCorner( face, 0 ) - inside ).Dot( face.normal );
		if( depth < nearestDepth )
		{
			nearest      = i;
			nearestDepth = depth;
		}
	}
	return nearest;
}

// Note: The shortest way out of the solid for the segment in the middle, which goes through it
LeastOverlap GetMiddleOverlap( const Polytope& middle, const Polytope& solid, const Vec3& onSolid )
{
	// Note: Rounding can have them apart when the segment only touches the surface, so on the nearest face
	LeastOverlap overlap;
	if( !GetLeastOverlapSAT( middle, solid, overlap ) )
	{
		const u32 nearest = GetNearestFace( solid, onSolid );
		return LeastOverlap{ AxisSource::SecondFace, -solid.faces[nearest].normal, 0.0f, 0, nearest };
	}

	// Note: A triangle's edges would let the capsule fall through the rest of the mesh
	if( solid.bOneSided )
	{
		const Vec3 normal = -solid.faces[0].normal;
		return LeastOverlap{ AxisSource::SecondFace, normal, middle.GetReach( normal ) + solid.GetReach( -normal ), 0, 0 };
	}
	return overlap;
}

// Note: The segment goes through the solid, so there is no gap between them to give the normal. The SAT finds it for the
// segment, and the radius goes on top
void MakeDeepManifold( const Capsule& capsule, const Polytope& solid, const Vec3& onSolid, ContactManifold& outManifold )
{
	const Segment&     segment = capsule.segment;
	const Polytope     middle( segment );
	const LeastOverlap overlap = GetMiddleOverlap( middle, solid, onSolid );
	if( overlap.source == AxisSource::Edges )
	{
		MakeManifoldSAT( middle, solid, overlap, outManifold );
		outManifold.points[0].position += overlap.normal * Scalar( capsule.radius * 0.5f );
		outManifold.points[0].depth += capsule.radius;
		return;
	}

	if( AddFacePoints( capsule, MakeShapeFace( solid, overlap.secondIndex ), outManifold ) )
		return;

	outManifold.normal = overlap.normal;
	const Vec3 deepest = segment.a.Dot( overlap.normal ) > segment.b.Dot( overlap.normal ) ? segment.a : segment.b;
	outManifold.AddPoint( deepest + overlap.normal * Scalar( capsule.radius ), deepest - overlap.normal * Scalar( overlap.depth ), MakeContactFeature( AxisSource::SecondFace, 0, overlap.secondIndex ) );
}

// Note: onSegment and onSolid are the nearest points of each
bool GetPolytopeContact( const Capsule& capsule, const Polytope& solid, const Vec3& onSegment, const Vec3& onSolid, ContactManifold& outManifold )
{
	outManifold          = ContactManifold();
	const float distance = onSegment.Distance( onSolid );
	if( distance > capsule.radius )
		return false;

	if( distance < kMinDistance )
	{
		MakeDeepManifold( capsule, solid, onSolid, outManifold );
		return true;
	}

	const Vec3 normal = ( onSolid - onSegment ) * Scalar( 1.0f / distance );
	const u32  face   = solid.GetFaceToward( -normal );
	if( solid.faces[face].normal.Dot( -normal ) > ContactManifold::kSameNormalCos && AddFacePoints( capsule, MakeShapeFace( solid, face ), outManifold ) )
		return true;

	// Todo: A capsule lying along an edge should get a point at each end too
	outManifold.normal = normal;
	outManifold.AddPoint( onSegment + normal * Scalar( capsule.radius ), onSolid, MakeContactFeature( AxisSource::Edges, 0, 0 ) );
	return true;
}
} // namespace

bool GetContact_SphereSphere( const Sphere& first, const Sphere& second, ContactManifold& outManifold )
{
	outManifold        = ContactManifold();
	const Vec3  offset = second.center - first.center;
	const float reach  = first.radius + second.radius;
	if( offset.LengthSq() > reach * reach )
		return false;

	// Note: With the same center any direction will do
	outManifold.normal = NormalizeSafe( offset, Vec3::V_Up );
	outManifold.AddPoint( first.center + outManifold.normal * Scalar( first.radius ), second.center - outManifold.normal * Scalar( second.radius ), 0 );
	return true;
}

bool GetContact_CapsuleCapsule( const Capsule& first, const Capsule& second, ContactManifold& outManifold )
{
	outManifold = ContactManifold();

	Vec3 onFirst;
	Vec3 onSecond;
	GetClosestPoints( first.segment, second.segment, onFirst, onSecond );
	const float distance = onFirst.Distance( onSecond );
	if( distance > first.radius + second.radius )
		return false;

	const Vec3 firstAlong  = NormalizeSafe( first.segment.b - first.segment.a );
	const Vec3 secondAlong = NormalizeSafe( second.segment.b - second.segment.a );
	const Vec3 across      = Cross( firstAlong, secondAlong );
	const Vec3 along       = firstAlong != Vec3::V_Zero ? firstAlong : secondAlong;
	if( distance > kMinDistance )
	{
		outManifold.normal = Normalize( onSecond - onFirst );
	}
	else if( along != Vec3::V_Zero )
	{
		// Note: Their middles cross, so sideways of both
		outManifold.normal = NormalizeSafe( across, GetPerpendicular( along ) );
	}

	// Note: Side by side they touch all along, so a point at each end of the part they share
	constexpr float kParallelSin = 0.05f;
	const bool      bBothLong    = firstAlong != Vec3::V_Zero && secondAlong != Vec3::V_Zero;
	if( bBothLong && across.LengthSq() < kParallelSin * kParallelSin )
	{
		const float length = first.segment.GetLength();
		const float a      = Clamp( ( second.segment.a - first.segment.a ).Dot( firstAlong ), 0.0f, length );
		const float b      = Clamp( ( second.segment.b - first.segment.a ).Dot( firstAlong ), 0.0f, length );
		if( Max( a, b ) - Min( a, b ) > first.radius * 0.01f )
		{
			const float ends[2] = { Min( a, b ), Max( a, b ) };
			for( u32 end = 0; end < 2; ++end )
			{
				const Vec3 inFirst       = first.segment.a + firstAlong * Scalar( ends[end] );
				const Vec3 inSecond      = GetClosestPoint( second.segment, inFirst );
				const Vec3 firstSurface  = inFirst + outManifold.normal * Scalar( first.radius );
				const Vec3 secondSurface = inSecond - outManifold.normal * Scalar( second.radius );
				if( ( firstSurface - secondSurface ).Dot( outManifold.normal ) >= 0.0f )
				{
					outManifold.AddPoint( firstSurface, secondSurface, end + 1 );
				}
			}
		}
	}

	if( outManifold.pointCount == 0 )
	{
		outManifold.AddPoint( onFirst + outManifold.normal * Scalar( first.radius ), onSecond - outManifold.normal * Scalar( second.radius ), 0 );
	}
	return true;
}

bool GetContact_CapsuleBox( const Capsule& first, const OrientedBox& second, ContactManifold& outManifold )
{
	Vec3 onSegment;
	Vec3 onBox;
	GetClosestPoints( first.segment, second, onSegment, onBox );
	return GetPolytopeContact( first, Polytope( second ), onSegment, onBox, outManifold );
}

bool GetContact_CapsuleTriangle( const Capsule& first, const Triangle& second, ContactManifold& outManifold )
{
	Vec3 onSegment;
	Vec3 onTriangle;
	GetClosestPoints( first.segment, second, onSegment, onTriangle );
	return GetPolytopeContact( first, Polytope( second ), onSegment, onTriangle, outManifold );
}
