#include "modelSelection.h"

#include "modelOperations.h"

#include <math/mathHelpers.h>

#include <algorithm>
#include <string>
#include <vector>

namespace
{
// Note: The squared distance from point to the segment between a and b, all in pixels
float GetDistanceToSegmentSq( Vec2 point, Vec2 a, Vec2 b )
{
	const Vec2  segment = b - a;
	const float lengthSq = segment.LengthSq();
	const float along    = lengthSq > 0.0f ? Clamp( ( ( point.x - a.x ) * segment.x + ( point.y - a.y ) * segment.y ) / lengthSq, 0.0f, 1.0f ) : 0.0f;
	const Vec2  closest  = a + segment * Scalar( along );
	return ( point - closest ).LengthSq();
}
} // namespace

bool ScreenProjection::Project( const Vec3& point, Vec2& outPixel ) const
{
	const Vec4 clip = modelViewProjection * Vec4( point, 1.0f );
	if( clip.w <= 0.0001f )
		return false;

	// Note: Clip space has y up, pixels have y down
	outPixel = Vec2( ( clip.x / clip.w * 0.5f + 0.5f ) * static_cast<float>( size.x ), ( 0.5f - clip.y / clip.w * 0.5f ) * static_cast<float>( size.y ) );
	return true;
}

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
	case SelectionMode::SubMesh:
		return "Sub-mesh";
	default:
		return "Mesh";
	}
}

u32 ModelSelection::GetSubMeshIndex( const PolygonMesh& mesh, u32 polygonIndex )
{
	const Polygon&                 polygon = mesh.polygons[polygonIndex];
	const std::vector<std::string> slots   = ModelOperations::GetSubMeshSlots( mesh, polygon.mesh );
	return static_cast<u32>( std::find( slots.begin(), slots.end(), polygon.materialSlot ) - slots.begin() );
}

u32 ModelSelection::FindNearestVertex( const PolygonMesh& mesh, u32 polygonIndex, const ScreenProjection& projection, Vec2 pixel )
{
	const Polygon& polygon      = mesh.polygons[polygonIndex];
	u32            nearest      = PolygonCorner::kNoIndex;
	float          bestDistance = 0.0f;
	for( u32 i = 0; i < polygon.cornerCount; ++i )
	{
		const u32 position = mesh.corners[polygon.firstCorner + i].position;

		Vec2 screen;
		if( !projection.Project( mesh.positions[position], screen ) )
			continue;

		const float distance = ( screen - pixel ).LengthSq();
		if( nearest == PolygonCorner::kNoIndex || distance < bestDistance )
		{
			nearest      = position;
			bestDistance = distance;
		}
	}
	return nearest;
}

bool ModelSelection::FindNearestEdge( const PolygonMesh& mesh, u32 polygonIndex, const ScreenProjection& projection, Vec2 pixel, PolygonEdge& outEdge )
{
	const Polygon& polygon      = mesh.polygons[polygonIndex];
	bool           bFound       = false;
	float          bestDistance = 0.0f;
	for( u32 i = 0; i < polygon.cornerCount; ++i )
	{
		const u32 from = mesh.corners[polygon.firstCorner + i].position;
		const u32 to   = mesh.corners[polygon.firstCorner + ( i + 1 ) % polygon.cornerCount].position;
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
	for( u32 i = 0; i < polygon.cornerCount; ++i )
	{
		const u32 position = mesh.corners[polygon.firstCorner + i].position;
		if( std::find( positions.begin(), positions.end(), position ) == positions.end() )
		{
			positions.push_back( position );
		}
	}
	return positions;
}

std::vector<u32> ModelSelection::GetMeshPolygons( const PolygonMesh& mesh, u32 meshIndex, int subMeshIndex )
{
	const std::vector<std::string> slots = ModelOperations::GetSubMeshSlots( mesh, meshIndex );
	if( subMeshIndex >= static_cast<int>( slots.size() ) )
		return {};

	std::vector<u32> polygons;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		if( polygon.mesh == meshIndex && ( subMeshIndex < 0 || polygon.materialSlot == slots[subMeshIndex] ) )
		{
			polygons.push_back( polygonIndex );
		}
	}
	return polygons;
}

std::vector<u32> ModelSelection::GetMeshPositions( const PolygonMesh& mesh, u32 meshIndex, int subMeshIndex )
{
	const std::vector<std::string> slots = ModelOperations::GetSubMeshSlots( mesh, meshIndex );
	if( subMeshIndex >= static_cast<int>( slots.size() ) )
		return {};

	std::vector<bool> bUsed( mesh.positions.size(), false );
	std::vector<u32>  positions;
	for( const Polygon& polygon : mesh.polygons )
	{
		if( polygon.mesh != meshIndex || ( subMeshIndex >= 0 && polygon.materialSlot != slots[subMeshIndex] ) )
			continue;

		for( u32 i = 0; i < polygon.cornerCount; ++i )
		{
			const u32 position = mesh.corners[polygon.firstCorner + i].position;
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
		for( u32 i = 0; i < polygon.cornerCount; ++i )
		{
			if( bMoved[mesh.corners[polygon.firstCorner + i].position] )
			{
				polygons.push_back( polygonIndex );
				break;
			}
		}
	}
	return polygons;
}

Vec3 ModelSelection::GetCentre( const PolygonMesh& mesh, const std::vector<u32>& positions )
{
	if( positions.empty() )
		return Vec3::V_Zero;

	Vec3 sum = Vec3::V_Zero;
	for( const u32 position : positions )
	{
		sum += mesh.positions[position];
	}
	return sum * Scalar( 1.0f / static_cast<float>( positions.size() ) );
}

Matrix44 ModelSelection::GetLocalMove( const Matrix44& start, const Matrix44& current, const Matrix44& pending )
{
	// Note: Undo the gizmo's start and redo its current, both in the world, between leaving and entering the model
	return pending.Inverse() * current * start.Inverse() * pending;
}

u32 ModelSelection::CountFacesAtVertex( const PolygonMesh& mesh, u32 positionIndex )
{
	u32 count = 0;
	for( const Polygon& polygon : mesh.polygons )
	{
		for( u32 i = 0; i < polygon.cornerCount; ++i )
		{
			if( mesh.corners[polygon.firstCorner + i].position == positionIndex )
			{
				++count;
				break;
			}
		}
	}
	return count;
}
