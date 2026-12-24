#include "intersection.h"

#include <core/math/geometry/closestPoint.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>

#include <math.h>

namespace
{

// Note: Whether the two boxes have a gap between them along axis
bool IsSeparatingAxis( const Vec3& axis, const OrientedBox& first, const OrientedBox& second )
{
	return fabsf( ( second.center - first.center ).Dot( axis ) ) > first.GetReach( axis ) + second.GetReach( axis );
}

// Note: Whether the triangle and the box at the origin have a gap between them along axis
bool IsSeparatingAxis( const Vec3& axis, const Vec3 corners[3], const AxisAlignedBox& box )
{
	const float a     = corners[0].Dot( axis );
	const float b     = corners[1].Dot( axis );
	const float c     = corners[2].Dot( axis );
	const float reach = box.GetReach( axis );
	return Min( a, Min( b, c ) ) > reach || Max( a, Max( b, c ) ) < -reach;
}

// Note: The corners are in the space of the box, which is at the origin
bool IntersectsBoxAtOrigin( const Vec3 corners[3], const AxisAlignedBox& box )
{
	const Vec3 boxAxes[3] = { Vec3::V_Right, Vec3::V_Up, Vec3::V_Back };
	for( const Vec3& axis : boxAxes )
	{
		if( IsSeparatingAxis( axis, corners, box ) )
			return false;
	}

	// Note: A triangle without area has no normal. The zero axis never separates, and its edges are still tested
	const Vec3 edges[3] = { corners[1] - corners[0], corners[2] - corners[1], corners[0] - corners[2] };
	if( IsSeparatingAxis( Cross( edges[0], edges[1] ), corners, box ) )
		return false;

	for( const Vec3& edge : edges )
	{
		for( const Vec3& boxAxis : boxAxes )
		{
			// Note: An edge along a box axis gives a zero axis. The other two edges already test that direction
			const Vec3 axis = Cross( edge, boxAxis );
			if( axis.LengthSq() <= eps_6 * edge.LengthSq() )
				continue;

			if( IsSeparatingAxis( axis, corners, box ) )
				return false;
		}
	}
	return true;
}

// Note: Whether the two triangles have a gap between them along axis
bool IsSeparatingAxis( const Vec3& axis, const Triangle& first, const Triangle& second )
{
	// Note: From a corner of the first, so rounding is the same far from the origin
	const float a = ( first.b - first.a ).Dot( axis );
	const float b = ( first.c - first.a ).Dot( axis );
	const float c = ( second.a - first.a ).Dot( axis );
	const float d = ( second.b - first.a ).Dot( axis );
	const float e = ( second.c - first.a ).Dot( axis );
	return Min( c, Min( d, e ) ) > Max( 0.0f, Max( a, b ) ) || Max( c, Max( d, e ) ) < Min( 0.0f, Min( a, b ) );
}

// Note: The lowest and highest distance from a plane to a shape
struct Span
{
	float lowest  = 0.0f;
	float highest = 0.0f;
};

Span MakeSpan( float center, float reach )
{
	return Span{ center - reach, center + reach };
}

Span GetSpan( const Plane& plane, const Segment& segment )
{
	const float a = plane.GetSignedDistance( segment.a );
	const float b = plane.GetSignedDistance( segment.b );
	return Span{ Min( a, b ), Max( a, b ) };
}

Span GetSpan( const Plane& plane, const Triangle& triangle )
{
	const float a = plane.GetSignedDistance( triangle.a );
	const float b = plane.GetSignedDistance( triangle.b );
	const float c = plane.GetSignedDistance( triangle.c );
	return Span{ Min( a, Min( b, c ) ), Max( a, Max( b, c ) ) };
}

Span GetSpan( const Plane& plane, const Sphere& sphere )
{
	return MakeSpan( plane.GetSignedDistance( sphere.center ), sphere.radius );
}

Span GetSpan( const Plane& plane, const AxisAlignedBox& box )
{
	return MakeSpan( plane.GetSignedDistance( box.center ), box.GetReach( plane.normal ) );
}

Span GetSpan( const Plane& plane, const OrientedBox& box )
{
	return MakeSpan( plane.GetSignedDistance( box.center ), box.GetReach( plane.normal ) );
}

Span GetSpan( const Plane& plane, const Capsule& capsule )
{
	const Span span = GetSpan( plane, capsule.segment );
	return Span{ span.lowest - capsule.radius, span.highest + capsule.radius };
}

Span GetSpan( const Plane& plane, const Cylinder& cylinder )
{
	// Note: The caps reach as far as the part of the normal that goes across the cylinder
	const Vec3  axis   = NormalizeSafe( cylinder.segment.b - cylinder.segment.a, Vec3::V_Up );
	const float along  = plane.normal.Dot( axis );
	const float across = cylinder.radius * sqrtf( Max( 1.0f - along * along, 0.0f ) );
	const Span  span   = GetSpan( plane, cylinder.segment );
	return Span{ span.lowest - across, span.highest + across };
}

PlaneSide GetSide( const Span& span )
{
	if( span.lowest > 0.0f )
		return PlaneSide::Front;
	if( span.highest < 0.0f )
		return PlaneSide::Behind;
	return PlaneSide::Crossing;
}

// Note: The planes of the frustum face inward, so a shape fully behind one of them is outside
template <typename Shape>
FrustumSide GetSideOf( const Frustum& frustum, const Shape& shape )
{
	bool bCrossing = false;
	for( const Plane& plane : frustum.planes )
	{
		const Span span = GetSpan( plane, shape );
		if( span.highest < 0.0f )
			return FrustumSide::Outside;

		bCrossing = bCrossing || span.lowest < 0.0f;
	}
	return bCrossing ? FrustumSide::Crossing : FrustumSide::Inside;
}
} // namespace

bool Intersects( const Sphere& first, const Sphere& second )
{
	const float reach = first.radius + second.radius;
	return first.center.DistanceSq( second.center ) <= reach * reach;
}

bool Intersects( const AxisAlignedBox& first, const AxisAlignedBox& second )
{
	for( int axis = 0; axis < 3; ++axis )
	{
		if( fabsf( first.center[axis] - second.center[axis] ) > first.halfSize[axis] + second.halfSize[axis] )
			return false;
	}
	return true;
}

bool Intersects( const OrientedBox& first, const OrientedBox& second )
{
	for( int i = 0; i < 3; ++i )
	{
		if( IsSeparatingAxis( first.axes[i], first, second ) || IsSeparatingAxis( second.axes[i], first, second ) )
			return false;
	}

	for( int i = 0; i < 3; ++i )
	{
		for( int j = 0; j < 3; ++j )
		{
			// Note: The length of the cross product is the sine of the angle between both axes
			const Vec3 axis = Cross( first.axes[i], second.axes[j] );
			if( axis.LengthSq() <= eps_6 )
				continue;

			if( IsSeparatingAxis( axis, first, second ) )
				return false;
		}
	}
	return true;
}

bool Intersects( const AxisAlignedBox& first, const OrientedBox& second )
{
	return Intersects( OrientedBox( first.center, Matrix33(), first.halfSize ), second );
}

bool Intersects( const Capsule& first, const Capsule& second )
{
	Vec3 onFirst;
	Vec3 onSecond;
	GetClosestPoints( first.segment, second.segment, onFirst, onSecond );
	const float reach = first.radius + second.radius;
	return onFirst.DistanceSq( onSecond ) <= reach * reach;
}

bool Intersects( const Sphere& sphere, const AxisAlignedBox& box )
{
	return GetClosestPoint( box, sphere.center ).DistanceSq( sphere.center ) <= sphere.radius * sphere.radius;
}

bool Intersects( const Sphere& sphere, const OrientedBox& box )
{
	return GetClosestPoint( box, sphere.center ).DistanceSq( sphere.center ) <= sphere.radius * sphere.radius;
}

bool Intersects( const Capsule& capsule, const Sphere& sphere )
{
	const float reach = capsule.radius + sphere.radius;
	return GetClosestPoint( capsule.segment, sphere.center ).DistanceSq( sphere.center ) <= reach * reach;
}

bool Intersects( const Capsule& capsule, const AxisAlignedBox& box )
{
	Vec3 onSegment;
	Vec3 onBox;
	GetClosestPoints( capsule.segment, box, onSegment, onBox );
	return onSegment.DistanceSq( onBox ) <= capsule.radius * capsule.radius;
}

bool Intersects( const Capsule& capsule, const OrientedBox& box )
{
	Vec3 onSegment;
	Vec3 onBox;
	GetClosestPoints( capsule.segment, box, onSegment, onBox );
	return onSegment.DistanceSq( onBox ) <= capsule.radius * capsule.radius;
}

bool Intersects( const Triangle& triangle, const Sphere& sphere )
{
	return GetClosestPoint( triangle, sphere.center ).DistanceSq( sphere.center ) <= sphere.radius * sphere.radius;
}

bool Intersects( const Triangle& triangle, const Capsule& capsule )
{
	Vec3 onSegment;
	Vec3 onTriangle;
	GetClosestPoints( capsule.segment, triangle, onSegment, onTriangle );
	return onSegment.DistanceSq( onTriangle ) <= capsule.radius * capsule.radius;
}

bool Intersects( const Triangle& first, const Triangle& second )
{
	const Vec3 firstEdges[3]  = { first.b - first.a, first.c - first.b, first.a - first.c };
	const Vec3 secondEdges[3] = { second.b - second.a, second.c - second.b, second.a - second.c };
	const Vec3 firstNormal    = Cross( firstEdges[0], firstEdges[1] );
	const Vec3 secondNormal   = Cross( secondEdges[0], secondEdges[1] );
	if( IsSeparatingAxis( firstNormal, first, second ) || IsSeparatingAxis( secondNormal, first, second ) )
		return false;

	for( const Vec3& firstEdge : firstEdges )
	{
		// Note: On the same plane every cross product of two edges is the normal, so the sides are what separates them
		if( IsSeparatingAxis( Cross( firstNormal, firstEdge ), first, second ) )
			return false;

		for( const Vec3& secondEdge : secondEdges )
		{
			const Vec3 axis = Cross( firstEdge, secondEdge );
			if( axis.LengthSq() > eps_6 * firstEdge.LengthSq() * secondEdge.LengthSq() && IsSeparatingAxis( axis, first, second ) )
				return false;
		}
	}
	for( const Vec3& secondEdge : secondEdges )
	{
		if( IsSeparatingAxis( Cross( secondNormal, secondEdge ), first, second ) )
			return false;
	}
	return true;
}

bool Intersects( const Triangle& triangle, const AxisAlignedBox& box )
{
	const Vec3 corners[3] = { triangle.a - box.center, triangle.b - box.center, triangle.c - box.center };
	return IntersectsBoxAtOrigin( corners, AxisAlignedBox( Vec3::V_Zero, box.halfSize ) );
}

bool Intersects( const Triangle& triangle, const OrientedBox& box )
{
	const Matrix33 toBox      = Transpose( box.axes );
	const Vec3     corners[3] = { toBox * ( triangle.a - box.center ), toBox * ( triangle.b - box.center ), toBox * ( triangle.c - box.center ) };
	return IntersectsBoxAtOrigin( corners, AxisAlignedBox( Vec3::V_Zero, box.halfSize ) );
}

PlaneSide GetPlaneSide( const Plane& plane, const Segment& segment )
{
	return GetSide( GetSpan( plane, segment ) );
}

PlaneSide GetPlaneSide( const Plane& plane, const Triangle& triangle )
{
	return GetSide( GetSpan( plane, triangle ) );
}

PlaneSide GetPlaneSide( const Plane& plane, const Sphere& sphere )
{
	return GetSide( GetSpan( plane, sphere ) );
}

PlaneSide GetPlaneSide( const Plane& plane, const AxisAlignedBox& box )
{
	return GetSide( GetSpan( plane, box ) );
}

PlaneSide GetPlaneSide( const Plane& plane, const OrientedBox& box )
{
	return GetSide( GetSpan( plane, box ) );
}

PlaneSide GetPlaneSide( const Plane& plane, const Capsule& capsule )
{
	return GetSide( GetSpan( plane, capsule ) );
}

PlaneSide GetPlaneSide( const Plane& plane, const Cylinder& cylinder )
{
	return GetSide( GetSpan( plane, cylinder ) );
}

FrustumSide GetFrustumSide( const Frustum& frustum, const Vec3& point )
{
	for( const Plane& plane : frustum.planes )
	{
		if( plane.GetSignedDistance( point ) < 0.0f )
			return FrustumSide::Outside;
	}
	return FrustumSide::Inside;
}

FrustumSide GetFrustumSide( const Frustum& frustum, const Sphere& sphere )
{
	return GetSideOf( frustum, sphere );
}

FrustumSide GetFrustumSide( const Frustum& frustum, const AxisAlignedBox& box )
{
	return GetSideOf( frustum, box );
}

FrustumSide GetFrustumSide( const Frustum& frustum, const OrientedBox& box )
{
	return GetSideOf( frustum, box );
}

FrustumSide GetFrustumSide( const Frustum& frustum, const Capsule& capsule )
{
	return GetSideOf( frustum, capsule );
}

FrustumSide GetFrustumSide( const Frustum& frustum, const Triangle& triangle )
{
	return GetSideOf( frustum, triangle );
}

FrustumSide GetFrustumSide( const Frustum& frustum, const Cylinder& cylinder )
{
	return GetSideOf( frustum, cylinder );
}
