#include "restingPoints.h"

#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/collider.h>
#include <core/physics/contacts/contactManifold.h>

#include <math.h>
#include <vector>

namespace
{
bool HasFeature( const std::vector<SupportPointInfo>& points, u32 feature )
{
	for( const SupportPointInfo& point : points )
	{
		if( point.feature == feature )
			return true;
	}
	return false;
}

// Note: The normal weighted by area, so that every point counts
Vec3 GetAreaNormal( const std::vector<SupportPointInfo>& points )
{
	Vec3 area = Vec3::V_Zero;
	for( u64 i = 2; i < points.size(); ++i )
	{
		area += Cross( points[i - 1].point - points[0].point, points[i].point - points[0].point );
	}
	return NormalizeSafe( area );
}

// Note: Makes the face with the normal of its points. Returns false when they aren't all on a plane, or something is past it
bool MakeFace( const Collider& collider, const RigidTransform& pose, const ShapeFace& points, ShapeFace& outFace )
{
	outFace.corners = points.corners;
	outFace.normal  = GetAreaNormal( points.corners );
	if( outFace.normal.Dot( points.normal ) < ContactManifold::kSameNormalCos )
		return false;

	Vec3 center = Vec3::V_Zero;
	for( const SupportPointInfo& corner : outFace.corners )
	{
		center += corner.point * Scalar( 1.0f / static_cast<float>( outFace.corners.size() ) );
	}

	// Note: Can't be smaller, as hulls merge faces that are nearly flat
	constexpr float kFlat = 0.001f;
	for( const SupportPointInfo& corner : outFace.corners )
	{
		if( fabsf( ( corner.point - center ).Dot( outFace.normal ) ) > kFlat )
			return false;
	}

	SupportPointInfo farthest;
	GetTransformedSupportPoint( collider, pose, outFace.normal, farthest );
	return ( farthest.point - center ).Dot( outFace.normal ) <= kFlat;
}
// Note: On a curve, the tilt moves the points sideways. So the edge is found again tilting only along itself, twice, as the first result
// is still a bit off
void StraightenEdge( const Collider& collider, const RigidTransform& pose, float tilt, ShapeFace& edge )
{
	for( u32 i = 0; i < 2 && edge.corners.size() == 2; ++i )
	{
		const Vec3 along = NormalizeSafe( edge.GetCorner( 1 ) - edge.GetCorner( 0 ) );
		GetTransformedSupportPoint( collider, pose, edge.normal - along * Scalar( tilt ), edge.corners[0] );
		GetTransformedSupportPoint( collider, pose, edge.normal + along * Scalar( tilt ), edge.corners[1] );
		if( edge.corners[0].feature == edge.corners[1].feature )
		{
			edge.corners.pop_back();
		}
	}

	// Note: On the rim of a cylinder the curve goes past the line between the points, so it isn't an edge and rests on a single point
	constexpr float  kPastEdge = 1e-4f;
	SupportPointInfo farthest;
	GetTransformedSupportPoint( collider, pose, edge.normal, farthest );
	const float reach = Max( edge.GetCorner( 0 ).Dot( edge.normal ), edge.GetCorner( 1 ).Dot( edge.normal ) );
	if( edge.corners.size() == 1 || farthest.point.Dot( edge.normal ) > reach + kPastEdge )
	{
		edge.corners = { farthest };
	}
}
} // namespace

void GetRestingPoints( const Collider& collider, const RigidTransform& pose, const Vec3& direction, ShapeFace& outPoints, float tilt )
{
	// Note: A limit, as on a curve there is always another point
	constexpr u64 kMaxPoints = 32;

	outPoints.normal = direction;
	outPoints.corners.clear();
	outPoints.corners.reserve( 8 );

	Vec3 x;
	Vec3 z;
	GetPerpendicularAxes( direction, x, z );
	SupportPointInfo support;
	for( const Vec3& side : { z, x, -z, -x } )
	{
		GetTransformedSupportPoint( collider, pose, direction + side * Scalar( tilt ), support );
		if( !HasFeature( outPoints.corners, support.feature ) )
		{
			outPoints.corners.push_back( support );
		}
	}

	// Note: Then looks out of each side between two points, until there is nothing past any of them
	u64 i = 0;
	while( outPoints.corners.size() > 1 && outPoints.corners.size() < kMaxPoints && i < outPoints.corners.size() )
	{
		const Vec3 outward = NormalizeSafe( Cross( outPoints.GetCorner( i + 1 ) - outPoints.GetCorner( i ), direction ) );
		GetTransformedSupportPoint( collider, pose, direction + outward * Scalar( tilt ), support );
		if( HasFeature( outPoints.corners, support.feature ) )
		{
			++i;
		}
		else
		{
			outPoints.corners.insert( outPoints.corners.begin() + i + 1, support );
		}
	}

	if( collider.IsCurved() && outPoints.corners.size() <= 2 )
	{
		StraightenEdge( collider, pose, tilt, outPoints );
	}
}

bool GetRestingFace( const Collider& collider, const RigidTransform& pose, const ShapeFace& points, ShapeFace& outFace )
{
	if( points.corners.size() < 3 )
		return false;
	if( MakeFace( collider, pose, points, outFace ) )
		return true;

	// Note: A nearby face that is nearly parallel can add its points and hide the real face. A smaller tilt only finds the real one
	constexpr float kNarrowTilt = kRestingTilt * 0.1f;
	ShapeFace       nearest;
	GetRestingPoints( collider, pose, points.normal, nearest, kNarrowTilt );
	return MakeFace( collider, pose, nearest, outFace );
}
