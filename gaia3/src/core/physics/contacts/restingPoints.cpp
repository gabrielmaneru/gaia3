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

// Note: By the area they cover, so all of them count
Vec3 GetAreaNormal( const std::vector<SupportPointInfo>& points )
{
	Vec3 area = Vec3::V_Zero;
	for( u64 i = 2; i < points.size(); ++i )
	{
		area += Cross( points[i - 1].point - points[0].point, points[i].point - points[0].point );
	}
	return NormalizeSafe( area );
}

// Note: With the normal of the points, which all have to be on it and nothing past them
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

	// Note: Not less, as hulls join the faces that are nearly flat together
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
// Note: The tilt moves the points around a curve, so an edge is only tilted along itself, which leaves them right under it. The one
// they were on was crooked too, so twice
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

	// Note: On a rim it isn't an edge, as the curve goes past it, and only rests on one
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
	// Note: Around something curved there is always another one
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

	// Note: Then out of each side they make, until nothing is past it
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

	// Note: A face around it that is nearly as flat gave some of the points, and can hide its own. Looking straighter only finds its own
	constexpr float kNarrowTilt = kRestingTilt * 0.1f;
	ShapeFace       nearest;
	GetRestingPoints( collider, pose, points.normal, nearest, kNarrowTilt );
	return MakeFace( collider, pose, nearest, outFace );
}
