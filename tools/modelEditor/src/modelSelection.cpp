#include "modelSelection.h"

#include <core/math/geometry/polygon.h>
#include <core/math/mathHelpers.h>
#include <core/utils/containers.h>

#include <algorithm>
#include <string>
#include <vector>

const char* ModelSelection::GetModeName( SelectionMode mode )
{
	switch( mode )
	{
	case SelectionMode::Vertex:
		return "Vertex";
	case SelectionMode::Edge:
		return "Edge";
	case SelectionMode::Face:
		return "Face";
	default:
		return "Sub-mesh";
	}
}

u32 ModelSelection::GetSubMeshIndex( const PolygonMesh& mesh, u32 polygonIndex )
{
	const Polygon&                 polygon = mesh.polygons[polygonIndex];
	const std::vector<std::string> slots   = mesh.GetMaterialSlots();
	return static_cast<u32>( IndexOf( slots, polygon.materialSlot ) );
}

u32 ModelSelection::FindNearestVertex( const PolygonMesh& mesh, u32 polygonIndex, const ScreenProjection& projection, Vec2 pixel )
{
	const Polygon& polygon        = mesh.polygons[polygonIndex];
	u32            nearest        = PolygonVertex::kNoIndex;
	float          bestDistanceSq = 0.0f;
	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		const u32 position = mesh.vertices[polygon.firstVertex + i].position;

		Vec2 screen;
		if( !projection.Project( mesh.positions[position], screen ) )
			continue;

		const float distanceSq = ( screen - pixel ).LengthSq();
		if( nearest == PolygonVertex::kNoIndex || distanceSq < bestDistanceSq )
		{
			nearest        = position;
			bestDistanceSq = distanceSq;
		}
	}
	return nearest;
}

bool ModelSelection::FindNearestEdge( const PolygonMesh& mesh, u32 polygonIndex, const ScreenProjection& projection, Vec2 pixel, PolygonEdge& outEdge )
{
	const Polygon& polygon      = mesh.polygons[polygonIndex];
	bool           bFound       = false;
	float          bestDistance = 0.0f;
	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		const u32 from = mesh.vertices[polygon.firstVertex + i].position;
		const u32 to   = mesh.vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position;
		if( from == to )
			continue;

		Vec2 fromPixel;
		Vec2 toPixel;
		if( !projection.Project( mesh.positions[from], fromPixel ) || !projection.Project( mesh.positions[to], toPixel ) )
			continue;

		const float distance = GetDistanceToSegmentSq( pixel, fromPixel, toPixel );
		if( !bFound || distance < bestDistance )
		{
			outEdge      = PolygonEdge{ Min( from, to ), Max( from, to ) };
			bestDistance = distance;
			bFound       = true;
		}
	}
	return bFound;
}

std::vector<u32> ModelSelection::GetPolygonPositions( const PolygonMesh& mesh, u32 polygonIndex )
{
	std::vector<u32> positions;
	const Polygon&   polygon = mesh.polygons[polygonIndex];
	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		const u32 position = mesh.vertices[polygon.firstVertex + i].position;
		if( !Contains( positions, position ) )
		{
			positions.push_back( position );
		}
	}
	return positions;
}

std::vector<u32> ModelSelection::GetMeshPolygons( const PolygonMesh& mesh, int subMeshIndex )
{
	const std::vector<std::string> slots = mesh.GetMaterialSlots();
	if( subMeshIndex >= static_cast<int>( slots.size() ) )
		return {};

	std::vector<u32> polygons;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		if( subMeshIndex < 0 || polygon.materialSlot == slots[subMeshIndex] )
		{
			polygons.push_back( polygonIndex );
		}
	}
	return polygons;
}

std::vector<u32> ModelSelection::GetMeshPositions( const PolygonMesh& mesh, int subMeshIndex )
{
	const std::vector<std::string> slots = mesh.GetMaterialSlots();
	if( subMeshIndex >= static_cast<int>( slots.size() ) )
		return {};

	std::vector<bool> bUsed( mesh.positions.size(), false );
	std::vector<u32>  positions;
	for( const Polygon& polygon : mesh.polygons )
	{
		if( subMeshIndex >= 0 && polygon.materialSlot != slots[subMeshIndex] )
			continue;

		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const u32 position = mesh.vertices[polygon.firstVertex + i].position;
			if( !bUsed[position] )
			{
				bUsed[position] = true;
				positions.push_back( position );
			}
		}
	}
	return positions;
}

std::vector<u32> ModelSelection::GetPolygonsAtPositions( const PolygonMesh& mesh, const std::vector<u32>& positions )
{
	std::vector<bool> bMoved( mesh.positions.size(), false );
	for( const u32 position : positions )
	{
		bMoved[position] = true;
	}

	std::vector<u32> polygons;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			if( bMoved[mesh.vertices[polygon.firstVertex + i].position] )
			{
				polygons.push_back( polygonIndex );
				break;
			}
		}
	}
	return polygons;
}

Vec3 ModelSelection::GetCenter( const PolygonMesh& mesh, const std::vector<u32>& positions )
{
	std::vector<Vec3> points;
	for( const u32 position : positions )
	{
		points.push_back( mesh.positions[position] );
	}
	return GetCentroid( points );
}

u32 ModelSelection::CountFacesAtVertex( const PolygonMesh& mesh, u32 positionIndex )
{
	u32 count = 0;
	for( const Polygon& polygon : mesh.polygons )
	{
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			if( mesh.vertices[polygon.firstVertex + i].position == positionIndex )
			{
				++count;
				break;
			}
		}
	}
	return count;
}

namespace
{
// Note: Whether the point is inside the rectangle, and can be seen when there is a depth map
bool IsPicked( const Vec3& point, const ScreenProjection& projection, const BoundingBox2D& area, const DepthMap* depthMap, float tolerance )
{
	Vec2  pixel;
	float depth = 0.0f;
	return projection.Project( point, pixel, depth ) && area.Contains( pixel ) && ( depthMap == nullptr || depthMap->IsVisible( pixel, depth, tolerance ) );
}

// Note: Cuts the segment with each side of the rectangle. It crosses it when some part is left
bool IsCrossing( const Vec2& a, const Vec2& b, const BoundingBox2D& area )
{
	const Vec2  direction = b - a;
	const float along[4]  = { -direction.x, direction.x, -direction.y, direction.y };
	const float room[4]   = { a.x - area.min.x, area.max.x - a.x, a.y - area.min.y, area.max.y - a.y };
	float       enter     = 0.0f;
	float       leave     = 1.0f;
	for( int side = 0; side < 4; ++side )
	{
		if( along[side] == 0.0f )
		{
			if( room[side] < 0.0f )
				return false;
			continue;
		}

		const float t = room[side] / along[side];
		if( along[side] < 0.0f )
		{
			enter = Max( enter, t );
		}
		else
		{
			leave = Min( leave, t );
		}
	}
	return enter <= leave;
}
} // namespace

std::vector<u32> ModelSelection::FindPositionsInRect( const PolygonMesh& mesh, const ScreenProjection& projection, const BoundingBox2D& area, const DepthMap* depthMap, float tolerance )
{
	std::vector<u32> picked;
	for( const u32 position : GetMeshPositions( mesh, -1 ) )
	{
		if( IsPicked( mesh.positions[position], projection, area, depthMap, tolerance ) )
		{
			picked.push_back( position );
		}
	}
	std::sort( picked.begin(), picked.end() );
	return picked;
}

std::vector<PolygonEdge> ModelSelection::FindEdgesInRect( const PolygonMesh& mesh, const ScreenProjection& projection, const BoundingBox2D& area, const DepthMap* depthMap, float tolerance )
{
	std::vector<PolygonEdge> picked;
	for( const PolygonEdge& edge : ModelOperations::GetEdges( mesh ) )
	{
		const Vec3& from = mesh.positions[edge.a];
		const Vec3& to   = mesh.positions[edge.b];
		Vec2        a;
		Vec2        b;
		if( !projection.Project( from, a ) || !projection.Project( to, b ) || !IsCrossing( a, b, area ) )
			continue;

		if( depthMap == nullptr )
		{
			picked.push_back( edge );
			continue;
		}

		// Note: Tests about two points per pixel. The ends are left out, as there a hidden edge touches the ones that can be seen
		const float length = a.Distance( b );
		const int   steps  = Min( Max( static_cast<int>( length * 2.0f ), 2 ), 4096 );
		bool        bSeen  = false;
		for( int step = 1; step < steps && !bSeen; ++step )
		{
			const Vec3 point = from + ( to - from ) * Scalar( static_cast<float>( step ) / static_cast<float>( steps ) );
			Vec2       pixel;
			if( !projection.Project( point, pixel ) || ( pixel - a ).LengthSq() < 9.0f || ( pixel - b ).LengthSq() < 9.0f )
				continue;

			bSeen = IsPicked( point, projection, area, depthMap, tolerance );
		}

		// Note: An edge that is too short to leave out its ends is tested at its middle
		if( bSeen || ( length < 6.0f && IsPicked( ( from + to ) * Scalar( 0.5f ), projection, area, depthMap, tolerance ) ) )
		{
			picked.push_back( edge );
		}
	}
	return picked;
}

std::vector<u32> ModelSelection::FindPolygonsInRect( const PolygonMesh& mesh, const ScreenProjection& projection, const BoundingBox2D& area )
{
	const Vec2 rectCorners[4] = { area.min, Vec2( area.max.x, area.min.y ), area.max, Vec2( area.min.x, area.max.y ) };

	std::vector<u32> picked;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon&    polygon = mesh.polygons[polygonIndex];
		std::vector<Vec2> pixels( polygon.vertexCount );
		bool              bAllInFront = true;
		bool              bTouches    = false;
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const bool bInFront = projection.Project( mesh.positions[mesh.vertices[polygon.firstVertex + i].position], pixels[i] );
			bAllInFront         = bAllInFront && bInFront;
			bTouches            = bTouches || ( bInFront && area.Contains( pixels[i] ) );
		}

		// Note: The face touches the rectangle when a side crosses it or the whole rectangle is inside the face. When a part of the face is behind
		// the camera, only its corners count
		for( u32 i = 0; bAllInFront && !bTouches && i < polygon.vertexCount; ++i )
		{
			bTouches = IsCrossing( pixels[i], pixels[( i + 1 ) % polygon.vertexCount], area );
		}
		for( u32 i = 1; bAllInFront && !bTouches && i + 1 < polygon.vertexCount; ++i )
		{
			for( const Vec2& corner : rectCorners )
			{
				Vec3 weights;
				if( GetBarycentric( pixels[0], pixels[i], pixels[i + 1], corner, weights ) && weights.x >= 0.0f && weights.y >= 0.0f && weights.z >= 0.0f )
				{
					bTouches = true;
				}
			}
		}
		if( bTouches )
		{
			picked.push_back( polygonIndex );
		}
	}
	return picked;
}
