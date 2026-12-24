#include "colliderOperations.h"

#include <core/math/conversions.h>
#include <core/math/geometry/polygon.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/utils/containers.h>

#include <algorithm>
#include <cfloat>
#include <math.h>

namespace ColliderOperations
{
namespace
{
// Note: How far each face has to move out, for the model to stick out by allowed at most
std::vector<float> GetFaceMoves( const ConvexHull& hull, const std::vector<Vec3>& points, float allowed )
{
	std::vector<float> moves;
	for( const Plane& plane : hull.GetPlanes() )
	{
		float farthest = 0.0f;
		for( const Vec3& point : points )
		{
			farthest = Max( farthest, plane.GetSignedDistance( point ) - allowed );
		}
		moves.push_back( farthest );
	}
	return moves;
}

// Note: How far to move the corner to be on the moved planes of its faces. With more than three planes there may be no such point, so it gives
// the nearest one by least squares
Vec3 GetCornerMove( const ConvexHull& hull, u32 corner, const std::vector<float>& moves )
{
	// Note: Added along every axis, as almost parallel faces would throw the corner very far
	constexpr float kStiffness = 0.02f;

	Matrix33 sum;
	for( int axis = 0; axis < 3; ++axis )
	{
		sum.Set( axis, axis, kStiffness );
	}

	Vec3  target   = Vec3::V_Zero;
	float farthest = 0.0f;
	hull.GetMesh().VisitCorner( corner, [&]( u32 halfEdge ) {
		const u32  face   = hull.GetMesh().GetHalfEdge( halfEdge ).face;
		const Vec3 normal = hull.GetPlanes()[face].normal;
		for( int column = 0; column < 3; ++column )
		{
			sum[column] += normal * Scalar( normal[column] );
		}
		target += normal * Scalar( moves[face] );
		farthest = Max( farthest, moves[face] );
	} );

	constexpr float kMaxReach = 4.0f;
	const Vec3      move      = Inverse( sum ) * target;
	const float     length    = move.Length();
	return length > farthest * kMaxReach ? move * Scalar( farthest * kMaxReach / length ) : move;
}

// Note: Scales the hull from its middle until the model sticks out by allowed at most
ConvexHull Grow( const ConvexHull& hull, const std::vector<Vec3>& points, float allowed )
{
	const Vec3               center = GetCentroid( hull.GetCorners() );
	const std::vector<float> moves  = GetFaceMoves( hull, points, allowed );
	float                    scale  = 1.0f;
	for( u64 face = 0; face < moves.size(); ++face )
	{
		scale = Max( scale, 1.0f + moves[face] / -hull.GetPlanes()[face].GetSignedDistance( center ) );
	}
	return hull.Transformed( MakeTranslation( center ) * MakeScale( Vec3( scale, scale, scale ) ) * MakeTranslation( -center ) );
}

ConvexHull Fit( ConvexHull hull, const std::vector<Vec3>& points, const ColliderSettings& settings )
{
	constexpr u32 kSteps = 8;

	const float allowed = FindFarthestPoint( hull, points ).distance * ( 1.0f - settings.fit );
	for( u32 step = 0; step < kSteps && FindFarthestPoint( hull, points ).distance > allowed; ++step )
	{
		const std::vector<float> moves   = GetFaceMoves( hull, points, allowed );
		std::vector<Vec3>        corners = hull.GetCorners();
		for( u32 corner = 0; corner < corners.size(); ++corner )
		{
			if( !Contains( settings.pinned, corners[corner] ) )
			{
				corners[corner] += GetCornerMove( hull, corner, moves );
			}
		}

		const ConvexHull moved( corners );
		hull = moved.IsEmpty() ? hull : moved;
	}

	// Note: Fixes what the steps couldn't, unless there are pinned corners, as it would move them
	return settings.pinned.empty() ? Grow( hull, points, allowed ) : hull;
}

Vec3 GetSideNormal( u32 side )
{
	Vec3 normal      = Vec3::V_Zero;
	normal[side / 2] = side % 2 == 0 ? 1.0f : -1.0f;
	return normal;
}

Plane GetCutPlane( const BoundingBox& bounds, const ColliderCut& cut )
{
	const Vec3  normal = GetSideNormal( cut.side );
	const float depth  = fabsf( normal.Dot( bounds.GetSize() ) ) * cut.depth;
	const Vec3  corner = cut.side % 2 == 0 ? bounds.max : bounds.min;
	return Plane::FromPointAndNormal( corner - normal * Scalar( depth ), normal );
}

// Note: The part of the polygon behind the plane. A hollow polygon can be left with sides that touch, which is fine for a hull
std::vector<Vec3> CutPolygon( const std::vector<Vec3>& points, const Plane& plane )
{
	// Note: A polygon that only touches the plane belongs to the other side
	constexpr float kTouching = 1e-4f;
	if( std::none_of( points.begin(), points.end(), [&plane]( const Vec3& point ) { return plane.GetSignedDistance( point ) < -kTouching; } ) )
		return {};

	std::vector<Vec3> behind;
	for( u64 i = 0; i < points.size(); ++i )
	{
		const Vec3& from         = points[i];
		const Vec3& to           = points[( i + 1 ) % points.size()];
		const float fromDistance = plane.GetSignedDistance( from );
		const float toDistance   = plane.GetSignedDistance( to );
		if( fromDistance <= 0.0f )
		{
			behind.push_back( from );
		}
		if( ( fromDistance < 0.0f && toDistance > 0.0f ) || ( fromDistance > 0.0f && toDistance < 0.0f ) )
		{
			behind.push_back( from + ( to - from ) * Scalar( fromDistance / ( fromDistance - toDistance ) ) );
		}
	}
	return behind;
}

// Note: Adds the solid angle of each triangle as seen from the point, with Van Oosterom and Strackee's formula. The point is inside when the
// polygons cover at least half of a sphere around it, so models with openings also work
bool IsInside( const std::vector<std::vector<Vec3>>& polygons, const Vec3& point )
{
	float covered = 0.0f;
	for( const std::vector<Vec3>& polygon : polygons )
	{
		for( u64 i = 1; i + 1 < polygon.size(); ++i )
		{
			const Vec3  a       = polygon[0] - point;
			const Vec3  b       = polygon[i] - point;
			const Vec3  c       = polygon[i + 1] - point;
			const float lengthA = a.Length();
			const float lengthB = b.Length();
			const float lengthC = c.Length();
			covered += 2.0f * atan2f( a.Dot( Cross( b, c ) ), lengthA * lengthB * lengthC + a.Dot( b ) * lengthC + b.Dot( c ) * lengthA + c.Dot( a ) * lengthB );
		}
	}

	constexpr float kHalfSphere = 2.0f * kPi;
	return fabsf( covered ) > kHalfSphere;
}

// Note: Adds the points inside the model where three planes meet. They are corners of the shape that the model's faces don't have
void AddInnerCorners( const std::vector<std::vector<Vec3>>& polygons, const std::vector<Plane>& planes, std::vector<Vec3>& outPoints )
{
	constexpr float kTouching = 1e-4f;
	for( u64 i = 0; i < planes.size(); ++i )
	{
		for( u64 j = i + 1; j < planes.size(); ++j )
		{
			for( u64 k = j + 1; k < planes.size(); ++k )
			{
				const Vec3  crossI = Cross( planes[j].normal, planes[k].normal );
				const Vec3  crossJ = Cross( planes[k].normal, planes[i].normal );
				const Vec3  crossK = Cross( planes[i].normal, planes[j].normal );
				const float volume = planes[i].normal.Dot( crossI );
				if( fabsf( volume ) < eps_6 )
					continue;

				const Vec3 corner  = ( crossI * Scalar( planes[i].distance ) + crossJ * Scalar( planes[j].distance ) + crossK * Scalar( planes[k].distance ) ) * Scalar( 1.0f / volume );
				const bool bBehind = std::all_of( planes.begin(), planes.end(), [&corner]( const Plane& plane ) { return plane.GetSignedDistance( corner ) < kTouching; } );
				if( bBehind && IsInside( polygons, corner ) )
				{
					outPoints.push_back( corner );
				}
			}
		}
	}
}

ColliderShape MakeHalf( const ColliderShape& shape, const ModelSource& source, const Plane& plane )
{
	ColliderShape half = shape;
	half.Editor_settings.planes.push_back( plane );
	std::erase_if( half.Editor_settings.pinned, [&plane]( const Vec3& corner ) { return plane.GetSignedDistance( corner ) > 0.0f; } );

	// Note: Only the other half keeps a cut that faces the same way as the plane, as that flat side is on it
	constexpr float kSameWay = 0.7f;
	std::erase_if( half.Editor_settings.cuts, [&plane]( const ColliderCut& cut ) { return GetSideNormal( cut.side ).Dot( plane.normal ) > kSameWay; } );

	half.hull = Generate( GetModelPoints( source, half.Editor_settings.meshes, half.Editor_settings.planes ), half.Editor_settings );
	return half;
}

// Note: Negative when the point is inside
float GetSignedDistance( const ColliderShape& shape, const Vec3& point )
{
	if( shape.type == ColliderType::Hull )
		return shape.hull.GetSignedDistance( point );

	const Vec3 local = TransformPoint( Inverse( shape.pose ), point );
	if( shape.type == ColliderType::Box )
	{
		const Vec3 out    = Max( local, -local ) - shape.size * Scalar( 0.5f );
		const Vec3 beside = Max( out, Vec3::V_Zero );
		return beside.Length() + Min( Max( out.x, Max( out.y, out.z ) ), 0.0f );
	}

	const float across = Vec2( local.x, local.z ).Length() - shape.radius;
	const float along  = fabsf( local.y ) - shape.height * 0.5f;
	if( shape.type == ColliderType::Cylinder )
		return Vec2( Max( across, 0.0f ), Max( along, 0.0f ) ).Length() + Min( Max( across, along ), 0.0f );

	// Note: Uses the distance to the line between the round ends. In a sphere both ends are the same point
	const float halfLine = shape.type == ColliderType::Capsule ? Max( shape.height * 0.5f - shape.radius, 0.0f ) : 0.0f;
	const Vec3  onLine( 0.0f, Clamp( local.y, -halfLine, halfLine ), 0.0f );
	return local.Distance( onLine ) - shape.radius;
}

void Unpin( ColliderShape& shape, const Vec3& corner )
{
	std::erase( shape.Editor_settings.pinned, corner );
}
} // namespace

std::vector<Vec3> GetModelPoints( const ModelSource& source, const std::vector<std::string>& meshes, const std::vector<Plane>& planes )
{
	std::vector<Vec3> points;
	for( u32 i = 0; i < source.meshes.size(); ++i )
	{
		const ModelSource::Mesh& mesh = source.meshes[i];
		if( !meshes.empty() && !Contains( meshes, mesh.name ) )
			continue;

		const Matrix44 matrix = source.GetMeshMatrix( i );
		if( planes.empty() )
		{
			for( const Vec3& position : mesh.geometry.positions )
			{
				points.push_back( TransformPoint( matrix, position ) );
			}
			continue;
		}

		std::vector<std::vector<Vec3>> polygons;
		for( const Polygon& polygon : mesh.geometry.polygons )
		{
			std::vector<Vec3>& corners = polygons.emplace_back();
			for( u32 j = 0; j < polygon.vertexCount; ++j )
			{
				const PolygonVertex& vertex = mesh.geometry.vertices[polygon.firstVertex + j];
				corners.push_back( TransformPoint( matrix, mesh.geometry.positions[vertex.position] ) );
			}

			std::vector<Vec3> rest = corners;
			for( const Plane& plane : planes )
			{
				rest = CutPolygon( rest, plane );
			}
			points.insert( points.end(), rest.begin(), rest.end() );
		}
		AddInnerCorners( polygons, planes, points );
	}
	return ConvexHull( points ).GetCorners();
}

ConvexHull Generate( const std::vector<Vec3>& points, const ColliderSettings& settings )
{
	std::vector<Vec3> all = settings.pinned;
	all.insert( all.end(), points.begin(), points.end() );

	ConvexHull hull( all, Clamp( settings.maxCorners, kMinCorners, kMaxCorners ), static_cast<u32>( settings.pinned.size() ) );
	if( hull.IsEmpty() )
		return hull;

	hull = Fit( hull, points, settings );
	for( const Plane& plane : settings.planes )
	{
		hull = Cut( hull, plane );
	}
	if( hull.IsEmpty() )
		return hull;

	const BoundingBox bounds = hull.GetBounds();
	for( const ColliderCut& cut : settings.cuts )
	{
		const ConvexHull rest = Cut( hull, GetCutPlane( bounds, cut ) );
		hull                  = rest.IsEmpty() ? hull : rest;
	}
	return hull.GetMesh().GetCornerCount() > kMaxCorners ? ConvexHull( hull.GetCorners(), kMaxCorners ) : hull;
}

FarthestPoint FindFarthestPoint( const ConvexHull& hull, const std::vector<Vec3>& points )
{
	FarthestPoint farthest;
	for( const Vec3& point : points )
	{
		const float distance = hull.GetSignedDistance( point );
		if( distance > farthest.distance )
		{
			farthest = FarthestPoint{ point, distance };
		}
	}
	return farthest;
}

FarthestPoint FindFarthestPoint( const ColliderData& data, const std::vector<Vec3>& points )
{
	const std::vector<const ColliderShape*> shapes = data.GetShapes();
	FarthestPoint                           farthest;
	if( shapes.empty() )
		return farthest;

	for( const Vec3& point : points )
	{
		float nearest = FLT_MAX;
		for( u64 i = 0; i < shapes.size() && nearest > farthest.distance; ++i )
		{
			nearest = Min( nearest, GetSignedDistance( *shapes[i], point ) );
		}
		if( nearest > farthest.distance )
		{
			farthest = FarthestPoint{ point, nearest };
		}
	}
	return farthest;
}

ConvexHull Cut( const ConvexHull& hull, const Plane& plane )
{
	std::vector<Vec3> points;
	for( const Vec3& corner : hull.GetCorners() )
	{
		if( plane.GetSignedDistance( corner ) <= 0.0f )
		{
			points.push_back( corner );
		}
	}
	if( points.size() == hull.GetCorners().size() )
		return hull;

	// Note: Adds the point where each edge crosses the plane
	const HalfEdgeMesh& mesh = hull.GetMesh();
	for( u32 i = 0; i < mesh.GetHalfEdgeCount(); ++i )
	{
		const Vec3  from         = mesh.GetCorner( mesh.GetHalfEdge( i ).corner );
		const Vec3  to           = mesh.GetCorner( mesh.GetEndCorner( i ) );
		const float fromDistance = plane.GetSignedDistance( from );
		const float toDistance   = plane.GetSignedDistance( to );
		if( fromDistance < 0.0f && toDistance > 0.0f )
		{
			points.push_back( from + ( to - from ) * Scalar( fromDistance / ( fromDistance - toDistance ) ) );
		}
	}
	return ConvexHull( points );
}

bool CutInTwo( const ColliderShape& shape, const ModelSource& source, const Plane& plane, ColliderShape& outBehind, ColliderShape& outFront )
{
	outBehind = MakeHalf( shape, source, plane );
	outFront  = MakeHalf( shape, source, Plane( -plane.normal, -plane.distance ) );
	return !outBehind.hull.IsEmpty() && !outFront.hull.IsEmpty();
}

bool AddCorner( ColliderShape& shape, const Vec3& point )
{
	if( shape.hull.GetMesh().GetCornerCount() >= kMaxCorners || HasCorner( shape.hull, point ) )
		return false;

	std::vector<Vec3> corners = shape.hull.GetCorners();
	corners.push_back( point );
	const ConvexHull hull( corners );
	if( !HasCorner( hull, point ) )
		return false;

	shape.hull = hull;
	SetPinned( shape, point, true );
	return true;
}

bool MoveCorner( ColliderShape& shape, const Vec3& corner, const Vec3& position )
{
	std::vector<Vec3> corners = shape.hull.GetCorners();
	for( Vec3& other : corners )
	{
		if( other == corner )
		{
			other = position;
		}
	}
	const ConvexHull hull( corners );
	if( hull.IsEmpty() )
		return false;

	shape.hull = hull;
	Unpin( shape, corner );
	SetPinned( shape, position, HasCorner( hull, position ) );
	return true;
}

bool DeleteCorner( ColliderShape& shape, const Vec3& corner )
{
	std::vector<Vec3> corners = shape.hull.GetCorners();
	if( std::erase( corners, corner ) == 0 )
		return false;

	const ConvexHull hull( corners );
	if( hull.IsEmpty() )
		return false;

	shape.hull = hull;
	Unpin( shape, corner );
	return true;
}

bool HasCorner( const ConvexHull& hull, const Vec3& corner )
{
	return Contains( hull.GetCorners(), corner );
}

bool IsPinned( const ColliderShape& shape, const Vec3& corner )
{
	return Contains( shape.Editor_settings.pinned, corner );
}

void SetPinned( ColliderShape& shape, const Vec3& corner, bool bPinned )
{
	Unpin( shape, corner );
	if( bPinned )
	{
		shape.Editor_settings.pinned.push_back( corner );
	}
}

bool SetType( ColliderShape& shape, ColliderType type, const ModelSource& source )
{
	if( type == ColliderType::Hull )
	{
		const ConvexHull hull = Generate( GetModelPoints( source, shape.Editor_settings.meshes, shape.Editor_settings.planes ), shape.Editor_settings );
		if( hull.IsEmpty() )
			return false;

		shape.hull = hull;
		shape.type = type;
		return true;
	}
	if( shape.type == ColliderType::Hull )
	{
		if( shape.hull.IsEmpty() )
			return false;

		// Note: Capsules and cylinders go along the longest side
		const BoundingBox bounds = shape.hull.GetBounds();
		const Vec3        size   = bounds.GetSize();
		shape.size               = size;
		shape.height             = Max( size.x, Max( size.y, size.z ) );
		Vec3  degrees            = Vec3::V_Zero;
		float radius             = Max( size.x, size.z ) * 0.5f;
		if( shape.height > size.y && shape.height == size.x )
		{
			degrees = Vec3( 0.0f, 0.0f, 90.0f );
			radius  = Max( size.y, size.z ) * 0.5f;
		}
		else if( shape.height > size.y )
		{
			degrees = Vec3( 90.0f, 0.0f, 0.0f );
			radius  = Max( size.x, size.y ) * 0.5f;
		}
		shape.radius = type == ColliderType::Sphere ? shape.height * 0.5f : radius;
		shape.pose   = RigidTransform( bounds.GetCenter(), type == ColliderType::Box || type == ColliderType::Sphere ? Quat::V_Identity : GetQuatFromEuler( degrees ) );
	}
	shape.type = type;
	return true;
}

void Transform( ColliderShape& shape, const Matrix44& matrix )
{
	shape.Transform( matrix );
	for( Vec3& corner : shape.Editor_settings.pinned )
	{
		corner = TransformPoint( matrix, corner );
	}

	for( Plane& plane : shape.Editor_settings.planes )
	{
		plane = plane.Transformed( matrix );
	}

	for( ColliderCut& cut : shape.Editor_settings.cuts )
	{
		const Vec3 direction = TransformDirection( matrix, GetSideNormal( cut.side ) );
		float      most      = 0.0f;
		for( u32 side = 0; side < ColliderCut::kSideCount; ++side )
		{
			const float along = direction.Dot( GetSideNormal( side ) );
			if( along > most )
			{
				most     = along;
				cut.side = side;
			}
		}
	}
}
} // namespace ColliderOperations
