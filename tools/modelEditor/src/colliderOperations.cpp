#include "colliderOperations.h"

#include <math/geometry/polygon.h>
#include <math/mathDefines.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>

#include <algorithm>
#include <cfloat>
#include <math.h>
#include <numbers>

namespace ColliderOperations
{
namespace
{
// Note: How far each face has to move out for the model to stick out by no more than allowed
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

// Note: Where the planes of the faces around the corner meet once moved, or the nearest to it by least squares, as more
// than three don't all meet
Vec3 GetCornerMove( const ConvexHull& hull, u32 corner, const std::vector<float>& moves )
{
	// Note: Added along every axis, so faces almost on the same plane don't throw the corner far along it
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

// Note: Bigger around its middle until the model sticks out by no more than allowed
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
			if( std::find( settings.pinned.begin(), settings.pinned.end(), corners[corner] ) == settings.pinned.end() )
			{
				corners[corner] += GetCornerMove( hull, corner, moves );
			}
		}

		const ConvexHull moved( corners );
		hull = moved.IsEmpty() ? hull : moved;
	}

	// Note: What the steps leave out, unless it would move what is pinned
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

// Note: What is behind the plane. The sides along it of a hollow polygon touch, which a hull doesn't mind
std::vector<Vec3> CutPolygon( const std::vector<Vec3>& points, const Plane& plane )
{
	// Note: One that only touches the plane is of what is on the other side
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

// Note: How much of a sphere around the point the polygons cover, half of it is enough for a model with openings. The
// solid angle of each triangle, from Van Oosterom and Strackee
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

	constexpr float kHalfSphere = 2.0f * std::numbers::pi_v<float>;
	return fabsf( covered ) > kHalfSphere;
}

// Note: Where three planes meet inside the model, a corner of the piece that none of the model's faces has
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

ColliderPiece MakeHalf( const ColliderPiece& piece, const ModelAsset& asset, const Plane& plane )
{
	ColliderPiece half = piece;
	half.settings.planes.push_back( plane );
	std::erase_if( half.settings.pinned, [&plane]( const Vec3& corner ) { return plane.GetSignedDistance( corner ) > 0.0f; } );

	// Note: A flat end stays in the half that has that side
	constexpr float kSameWay = 0.7f;
	std::erase_if( half.settings.cuts, [&plane]( const ColliderCut& cut ) { return GetSideNormal( cut.side ).Dot( plane.normal ) > kSameWay; } );

	half.hull = Generate( GetModelPoints( asset, half.settings.meshes, half.settings.planes ), half.settings );
	return half;
}

void Unpin( ColliderPiece& piece, const Vec3& corner )
{
	std::erase( piece.settings.pinned, corner );
}
} // namespace

std::vector<Vec3> GetModelPoints( const ModelAsset& asset, const std::vector<std::string>& meshes, const std::vector<Plane>& planes )
{
	std::vector<Vec3> points;
	for( u32 i = 0; i < asset.meshes.size(); ++i )
	{
		const ModelAsset::Mesh& mesh = asset.meshes[i];
		if( !meshes.empty() && std::find( meshes.begin(), meshes.end(), mesh.name ) == meshes.end() )
			continue;

		const Matrix44 matrix = asset.GetMeshMatrix( i );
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

FarthestPoint FindFarthestPoint( const std::vector<ColliderPiece>& pieces, const std::vector<Vec3>& points )
{
	FarthestPoint farthest;
	if( pieces.empty() )
		return farthest;

	for( const Vec3& point : points )
	{
		float nearest = FLT_MAX;
		for( u64 i = 0; i < pieces.size() && nearest > farthest.distance; ++i )
		{
			nearest = Min( nearest, pieces[i].hull.GetSignedDistance( point ) );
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

	// Note: Where each edge goes through it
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

bool CutInTwo( const ColliderPiece& piece, const ModelAsset& asset, const Plane& plane, ColliderPiece& outBehind, ColliderPiece& outFront )
{
	outBehind = MakeHalf( piece, asset, plane );
	outFront  = MakeHalf( piece, asset, Plane( -plane.normal, -plane.distance ) );
	return !outBehind.hull.IsEmpty() && !outFront.hull.IsEmpty();
}

bool AddCorner( ColliderPiece& piece, const Vec3& point )
{
	if( piece.hull.GetMesh().GetCornerCount() >= kMaxCorners || HasCorner( piece.hull, point ) )
		return false;

	std::vector<Vec3> corners = piece.hull.GetCorners();
	corners.push_back( point );
	const ConvexHull hull( corners );
	if( !HasCorner( hull, point ) )
		return false;

	piece.hull = hull;
	SetPinned( piece, point, true );
	return true;
}

bool MoveCorner( ColliderPiece& piece, const Vec3& corner, const Vec3& position )
{
	std::vector<Vec3> corners = piece.hull.GetCorners();
	std::replace( corners.begin(), corners.end(), corner, position );
	const ConvexHull hull( corners );
	if( hull.IsEmpty() )
		return false;

	piece.hull = hull;
	Unpin( piece, corner );
	SetPinned( piece, position, HasCorner( hull, position ) );
	return true;
}

bool DeleteCorner( ColliderPiece& piece, const Vec3& corner )
{
	std::vector<Vec3> corners = piece.hull.GetCorners();
	if( std::erase( corners, corner ) == 0 )
		return false;

	const ConvexHull hull( corners );
	if( hull.IsEmpty() )
		return false;

	piece.hull = hull;
	Unpin( piece, corner );
	return true;
}

bool HasCorner( const ConvexHull& hull, const Vec3& corner )
{
	return std::find( hull.GetCorners().begin(), hull.GetCorners().end(), corner ) != hull.GetCorners().end();
}

bool IsPinned( const ColliderPiece& piece, const Vec3& corner )
{
	return std::find( piece.settings.pinned.begin(), piece.settings.pinned.end(), corner ) != piece.settings.pinned.end();
}

void SetPinned( ColliderPiece& piece, const Vec3& corner, bool bPinned )
{
	Unpin( piece, corner );
	if( bPinned )
	{
		piece.settings.pinned.push_back( corner );
	}
}

void Transform( ColliderPiece& piece, const Matrix44& matrix )
{
	piece.hull = piece.hull.Transformed( matrix );
	for( Vec3& corner : piece.settings.pinned )
	{
		corner = TransformPoint( matrix, corner );
	}

	for( Plane& plane : piece.settings.planes )
	{
		plane = plane.Transformed( matrix );
	}

	for( ColliderCut& cut : piece.settings.cuts )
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
