#include "intersection.h"

#include <math/geometry/closestPoint.h>
#include <math/mathDefines.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>

#include <math.h>

namespace
{
// Note: How far the box reaches from its center along axis, its half sizes along it
float GetReach( const OrientedBox& box, const Vec3& axis )
{
	return box.halfSize.x * fabsf( box.axes[0].Dot( axis ) ) + box.halfSize.y * fabsf( box.axes[1].Dot( axis ) )
	       + box.halfSize.z * fabsf( box.axes[2].Dot( axis ) );
}

// Note: Whether the boxes' shadows on axis are apart
bool IsSeparatingAxis( const Vec3& axis, const OrientedBox& first, const OrientedBox& second )
{
	return fabsf( ( second.center - first.center ).Dot( axis ) ) > GetReach( first, axis ) + GetReach( second, axis );
}

// Note: Whether the shadows on axis of the triangle and of the box at the origin along the world's axes are apart
bool IsSeparatingAxis( const Vec3& axis, const Vec3 corners[3], const Vec3& halfSize )
{
	const float a     = corners[0].Dot( axis );
	const float b     = corners[1].Dot( axis );
	const float c     = corners[2].Dot( axis );
	const float reach = halfSize.x * fabsf( axis.x ) + halfSize.y * fabsf( axis.y ) + halfSize.z * fabsf( axis.z );
	return Min( a, Min( b, c ) ) > reach || Max( a, Max( b, c ) ) < -reach;
}

// Note: The triangle's corners in the space of a box at the origin along the world's axes
bool IntersectsBoxAtOrigin( const Vec3 corners[3], const Vec3& halfSize )
{
	const Vec3 boxAxes[3] = { Vec3::V_Right, Vec3::V_Up, Vec3::V_Back };
	for( const Vec3& axis : boxAxes )
	{
		if( IsSeparatingAxis( axis, corners, halfSize ) )
			return false;
	}

	// Note: A triangle with no area has no normal, the zero axis never separates and the edges still test it
	const Vec3 edges[3] = { corners[1] - corners[0], corners[2] - corners[1], corners[0] - corners[2] };
	if( IsSeparatingAxis( Cross( edges[0], edges[1] ), corners, halfSize ) )
		return false;

	for( const Vec3& edge : edges )
	{
		for( const Vec3& boxAxis : boxAxes )
		{
			// Note: An edge along a box axis adds nothing, the other two edges' crosses already test that direction
			const Vec3 axis = Cross( edge, boxAxis );
			if( axis.LengthSq() <= eps_6 * edge.LengthSq() )
				continue;

			if( IsSeparatingAxis( axis, corners, halfSize ) )
				return false;
		}
	}
	return true;
}

// Note: The lowest and highest signed distance of a shape from a plane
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
	const Vec3& n = plane.normal;
	return MakeSpan( plane.GetSignedDistance( box.center ), box.halfSize.x * fabsf( n.x ) + box.halfSize.y * fabsf( n.y ) + box.halfSize.z * fabsf( n.z ) );
}

Span GetSpan( const Plane& plane, const OrientedBox& box )
{
	return MakeSpan( plane.GetSignedDistance( box.center ), GetReach( box, plane.normal ) );
}

Span GetSpan( const Plane& plane, const Capsule& capsule )
{
	const Span span = GetSpan( plane, capsule.segment );
	return Span{ span.lowest - capsule.radius, span.highest + capsule.radius };
}

PlaneSide GetSide( const Span& span )
{
	if( span.lowest > 0.0f )
		return PlaneSide::Front;
	if( span.highest < 0.0f )
		return PlaneSide::Behind;
	return PlaneSide::Crossing;
}

// Note: The frustum's planes face inward, so a shape fully behind one is outside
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
			// Note: Its length is the sine between the two axes
			const Vec3 axis = Cross( first.axes[i], second.axes[j] );
			if( axis.LengthSq() <= eps_6 )
				continue;

			if( IsSeparatingAxis( axis, first, second ) )
				return false;
		}
	}
	return true;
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

bool Intersects( const Triangle& triangle, const AxisAlignedBox& box )
{
	const Vec3 corners[3] = { triangle.a - box.center, triangle.b - box.center, triangle.c - box.center };
	return IntersectsBoxAtOrigin( corners, box.halfSize );
}

bool Intersects( const Triangle& triangle, const OrientedBox& box )
{
	const Matrix33 toBox      = Transpose( box.axes );
	const Vec3     corners[3] = { toBox * ( triangle.a - box.center ), toBox * ( triangle.b - box.center ), toBox * ( triangle.c - box.center ) };
	return IntersectsBoxAtOrigin( corners, box.halfSize );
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
