#include "modelOperations.h"

#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace
{
Vec3 NormalizedOr( const Vec3& value, const Vec3& fallback )
{
	return value.LengthSq() > 1e-20f ? value.Normalized() : fallback;
}

// Note: Newell's method gives a sensible normal even for a polygon that isn't quite flat
Vec3 GetPolygonNormal( const PolygonMesh& mesh, const Polygon& polygon )
{
	Vec3 normal = Vec3::V_Zero;
	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		const Vec3& current = mesh.positions[mesh.vertices[polygon.firstVertex + i].position];
		const Vec3& next    = mesh.positions[mesh.vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position];
		normal.x += ( current.y - next.y ) * ( current.z + next.z );
		normal.y += ( current.z - next.z ) * ( current.x + next.x );
		normal.z += ( current.x - next.x ) * ( current.y + next.y );
	}
	return NormalizedOr( normal, Vec3::V_Zero );
}

// Note: In radians
float GetVertexAngle( const PolygonMesh& mesh, const Polygon& polygon, u32 vertex )
{
	const Vec3& position = mesh.positions[mesh.vertices[polygon.firstVertex + vertex].position];
	const Vec3& previous = mesh.positions[mesh.vertices[polygon.firstVertex + ( vertex + polygon.vertexCount - 1 ) % polygon.vertexCount].position];
	const Vec3& next     = mesh.positions[mesh.vertices[polygon.firstVertex + ( vertex + 1 ) % polygon.vertexCount].position];

	const Vec3 toPrevious = NormalizedOr( previous - position, Vec3::V_Zero );
	const Vec3 toNext     = NormalizedOr( next - position, Vec3::V_Zero );
	return acosf( Clamp( Dot( toPrevious, toNext ), -1.0f, 1.0f ) );
}

// Note: Where they share more sides than that one the outline folds back, those folds are taken out
std::vector<PolygonVertex> AddToOutline( const PolygonMesh& mesh, const std::vector<PolygonVertex>& outline, const Polygon& polygon, u32 from, u32 to )
{
	const u64 count = outline.size();
	u64       side  = count;
	for( u64 i = 0; i < count && side == count; ++i )
	{
		if( outline[i].position == from && outline[( i + 1 ) % count].position == to )
		{
			side = i;
		}
	}

	u32 start = polygon.vertexCount;
	for( u32 k = 0; k < polygon.vertexCount && start == polygon.vertexCount; ++k )
	{
		if( mesh.vertices[polygon.firstVertex + k].position == to && mesh.vertices[polygon.firstVertex + ( k + 1 ) % polygon.vertexCount].position == from )
		{
			start = k;
		}
	}

	if( side == count || start == polygon.vertexCount )
		return {};

	std::vector<PolygonVertex> joined;
	for( u64 i = 1; i <= count; ++i )
	{
		joined.push_back( outline[( side + i ) % count] );
	}
	for( u32 k = 2; k < polygon.vertexCount; ++k )
	{
		joined.push_back( mesh.vertices[polygon.firstVertex + ( start + k ) % polygon.vertexCount] );
	}

	// Note: A vertex whose neighbours are the same position is the tip of a fold
	bool bFolded = true;
	while( bFolded && joined.size() >= 3 )
	{
		bFolded = false;
		for( u64 i = 0; i < joined.size() && !bFolded; ++i )
		{
			const u64 size = joined.size();
			const u64 next = ( i + 1 ) % size;
			if( joined[( i + size - 1 ) % size].position == joined[next].position )
			{
				joined.erase( joined.begin() + static_cast<i64>( Max( i, next ) ) );
				joined.erase( joined.begin() + static_cast<i64>( Min( i, next ) ) );
				bFolded = true;
			}
		}
	}
	return joined;
}

// Note: A straight vertex counts too
bool IsConvexOutline( const PolygonMesh& mesh, const std::vector<PolygonVertex>& outline, const Vec3& normal )
{
	if( outline.size() < 3 )
		return false;

	std::unordered_set<u32> positions;
	for( const PolygonVertex& vertex : outline )
	{
		if( !positions.insert( vertex.position ).second )
			return false;
	}

	for( u64 i = 0; i < outline.size(); ++i )
	{
		const Vec3& previous = mesh.positions[outline[( i + outline.size() - 1 ) % outline.size()].position];
		const Vec3& current  = mesh.positions[outline[i].position];
		const Vec3& next     = mesh.positions[outline[( i + 1 ) % outline.size()].position];
		if( Dot( Cross( current - previous, next - current ), normal ) < -1e-6f )
			return false;
	}
	return true;
}

// Note: Drawing spreads UVs evenly over each triangle, so joined faces must share one such mapping
struct PlanarUVMap
{
	bool  bUsable = false;
	bool  bHasUVs = false;
	Vec3  origin  = Vec3::V_Zero;
	Vec3  edge1   = Vec3::V_Zero;
	Vec3  edge2   = Vec3::V_Zero;
	float dot11   = 0.0f;
	float dot12   = 0.0f;
	float dot22   = 0.0f;
	float det     = 0.0f;

	std::array<Vec2, 3> uvs;
};

// Note: Vertices 0, 1 and the first after them that isn't in line with them
PlanarUVMap GetPlanarUVMap( const PolygonMesh& mesh, const Polygon& polygon )
{
	PlanarUVMap map;
	auto        vertex = [&]( u32 i ) -> const PolygonVertex& { return mesh.vertices[polygon.firstVertex + i]; };
	if( polygon.vertexCount < 3 )
		return map;

	map.bHasUVs = vertex( 0 ).uv != PolygonVertex::kNoIndex;
	map.origin  = mesh.positions[vertex( 0 ).position];
	map.edge1   = mesh.positions[vertex( 1 ).position] - map.origin;
	for( u32 i = 2; i < polygon.vertexCount; ++i )
	{
		map.edge2 = mesh.positions[vertex( i ).position] - map.origin;
		map.dot11 = Dot( map.edge1, map.edge1 );
		map.dot12 = Dot( map.edge1, map.edge2 );
		map.dot22 = Dot( map.edge2, map.edge2 );
		map.det   = map.dot11 * map.dot22 - map.dot12 * map.dot12;
		if( map.det <= 1e-6f * map.dot11 * map.dot22 )
			continue;

		const std::array<u32, 3> vertices = { 0, 1, i };
		for( u64 k = 0; k < vertices.size(); ++k )
		{
			const u32 uv = vertex( vertices[k] ).uv;
			if( ( uv != PolygonVertex::kNoIndex ) != map.bHasUVs )
				return map;

			map.uvs[k] = map.bHasUVs ? mesh.uvs[uv] : Vec2::V_Zero;
		}
		map.bUsable = true;
		return map;
	}
	return map;
}

// Note: Files often write UVs to four decimals, so a little off still counts
bool FollowsPlanarUVMap( const PolygonMesh& mesh, const PlanarUVMap& map, const Polygon& polygon )
{
	if( !map.bUsable )
		return false;

	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		const PolygonVertex& vertex = mesh.vertices[polygon.firstVertex + i];
		if( ( vertex.uv != PolygonVertex::kNoIndex ) != map.bHasUVs )
			return false;
		if( !map.bHasUVs )
			continue;

		// Note: Where the position sits along the two edges, then the UV the same distance along theirs
		const Vec3   offset = mesh.positions[vertex.position] - map.origin;
		const float  along1 = Dot( offset, map.edge1 );
		const float  along2 = Dot( offset, map.edge2 );
		const Scalar s( ( along1 * map.dot22 - along2 * map.dot12 ) / map.det );
		const Scalar t( ( along2 * map.dot11 - along1 * map.dot12 ) / map.det );
		const Vec2   error = map.uvs[0] + ( map.uvs[1] - map.uvs[0] ) * s + ( map.uvs[2] - map.uvs[0] ) * t - mesh.uvs[vertex.uv];
		if( error.LengthSq() > 2e-3f * 2e-3f )
			return false;
	}
	return true;
}
// Note: The exact bits, so equal normals share one entry
std::array<u32, 3> GetBits( const Vec3& value )
{
	std::array<u32, 3> bits;
	std::memcpy( &bits[0], &value.x, sizeof( float ) );
	std::memcpy( &bits[1], &value.y, sizeof( float ) );
	std::memcpy( &bits[2], &value.z, sizeof( float ) );
	return bits;
}

struct BitsHasher
{
	u64 operator()( const std::array<u32, 3>& bits ) const { return ( static_cast<u64>( bits[0] ) * 73856093u ) ^ ( static_cast<u64>( bits[1] ) * 19349663u ) ^ ( static_cast<u64>( bits[2] ) * 83492791u ); }
};

// Note: Returns each old index's new one, kNoIndex for dropped
template <typename T>
std::vector<u32> Compact( std::vector<T>& stream, const std::vector<bool>& bUsed )
{
	std::vector<u32> newIndex( stream.size(), PolygonVertex::kNoIndex );
	std::vector<T>   kept;
	for( u64 i = 0; i < stream.size(); ++i )
	{
		if( bUsed[i] )
		{
			newIndex[i] = static_cast<u32>( kept.size() );
			kept.push_back( stream[i] );
		}
	}
	stream = std::move( kept );
	return newIndex;
}

u64 RemoveUnusedNormals( PolygonMesh& mesh )
{
	std::vector<bool> bUsed( mesh.normals.size(), false );
	for( const PolygonVertex& vertex : mesh.vertices )
	{
		if( vertex.normal != PolygonVertex::kNoIndex )
		{
			bUsed[vertex.normal] = true;
		}
	}

	const u64              before   = mesh.normals.size();
	const std::vector<u32> newIndex = Compact( mesh.normals, bUsed );
	for( PolygonVertex& vertex : mesh.vertices )
	{
		if( vertex.normal != PolygonVertex::kNoIndex )
		{
			vertex.normal = newIndex[vertex.normal];
		}
	}
	return before - mesh.normals.size();
}

void KeepPolygons( PolygonMesh& mesh, const std::function<bool( const Polygon& )>& keep )
{
	std::vector<Polygon>       polygons;
	std::vector<PolygonVertex> vertices;
	for( const Polygon& polygon : mesh.polygons )
	{
		if( !keep( polygon ) )
			continue;

		Polygon kept     = polygon;
		kept.firstVertex = static_cast<u32>( vertices.size() );
		vertices.insert( vertices.end(), mesh.vertices.begin() + polygon.firstVertex, mesh.vertices.begin() + polygon.firstVertex + polygon.vertexCount );
		polygons.push_back( std::move( kept ) );
	}
	mesh.polygons = std::move( polygons );
	mesh.vertices = std::move( vertices );
}

std::array<i64, 3> GetCell( const Vec3& position, float size )
{
	return { static_cast<i64>( std::floor( position.x / size ) ), static_cast<i64>( std::floor( position.y / size ) ), static_cast<i64>( std::floor( position.z / size ) ) };
}

struct CellHasher
{
	u64 operator()( const std::array<i64, 3>& cell ) const { return ( static_cast<u64>( cell[0] ) * 73856093u ) ^ ( static_cast<u64>( cell[1] ) * 19349663u ) ^ ( static_cast<u64>( cell[2] ) * 83492791u ); }
};
} // namespace

void ModelOperations::Transform( PolygonMesh& mesh, const Matrix44& transform )
{
	mesh.Transform( transform );
}

void ModelOperations::FlipFaces( PolygonMesh& mesh )
{
	for( const Polygon& polygon : mesh.polygons )
	{
		std::reverse( mesh.vertices.begin() + polygon.firstVertex, mesh.vertices.begin() + polygon.firstVertex + polygon.vertexCount );
	}

	for( Vec3& normal : mesh.normals )
	{
		normal = -normal;
	}
}

void ModelOperations::AutoSmooth( PolygonMesh& mesh, float smoothingAngle, const std::vector<u32>& polygonIndices )
{
	const bool bAll = polygonIndices.empty();

	// Note: Only the polygons around the smoothed ones need a normal, so smoothing a few faces stays quick
	std::vector<bool> bPositionNeeded( mesh.positions.size(), bAll );
	for( const u32 polygonIndex : polygonIndices )
	{
		if( polygonIndex >= mesh.polygons.size() )
			continue;

		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 vertex = 0; vertex < polygon.vertexCount; ++vertex )
		{
			bPositionNeeded[mesh.vertices[polygon.firstVertex + vertex].position] = true;
		}
	}

	std::vector<std::vector<std::pair<u32, u32>>> verticesAtPosition( mesh.positions.size() );
	std::vector<Vec3>                             polygonNormals( mesh.polygons.size() );
	std::vector<bool>                             bNormalKnown( mesh.polygons.size(), false );
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 vertex = 0; vertex < polygon.vertexCount; ++vertex )
		{
			const u32 position = mesh.vertices[polygon.firstVertex + vertex].position;
			if( !bPositionNeeded[position] )
				continue;

			verticesAtPosition[position].push_back( { polygonIndex, vertex } );
			if( !bNormalKnown[polygonIndex] )
			{
				polygonNormals[polygonIndex] = GetPolygonNormal( mesh, polygon );
				bNormalKnown[polygonIndex]   = true;
			}
		}
	}

	// Note: A small allowance, so polygons exactly at the limit still count
	const float minimumCosine = cosf( ToRadians( Clamp( smoothingAngle, 0.0f, 180.0f ) ) ) - 1e-4f;

	std::unordered_map<std::array<u32, 3>, u32, BitsHasher> normalLookup;
	auto                                                    smoothPolygon = [&]( u32 polygonIndex ) {
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 vertex = 0; vertex < polygon.vertexCount; ++vertex )
		{
			PolygonVertex& polygonVertex = mesh.vertices[polygon.firstVertex + vertex];

			Vec3 sum = Vec3::V_Zero;
			for( const auto& [otherPolygon, otherVertex] : verticesAtPosition[polygonVertex.position] )
			{
				if( Dot( polygonNormals[polygonIndex], polygonNormals[otherPolygon] ) >= minimumCosine )
				{
					sum += polygonNormals[otherPolygon] * Scalar( GetVertexAngle( mesh, mesh.polygons[otherPolygon], otherVertex ) );
				}
			}

			const Vec3 normal = NormalizedOr( sum, NormalizedOr( polygonNormals[polygonIndex], Vec3::V_Up ) );

			// Note: Equal normals share one entry, as OBJ files keep them
			const auto [lookupIt, bNew] = normalLookup.try_emplace( GetBits( normal ), static_cast<u32>( mesh.normals.size() ) );
			if( bNew )
			{
				mesh.normals.push_back( normal );
			}
			polygonVertex.normal = lookupIt->second;
		}
	};

	if( bAll )
	{
		for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
		{
			smoothPolygon( polygonIndex );
		}
	}
	else
	{
		for( const u32 polygonIndex : polygonIndices )
		{
			if( polygonIndex < mesh.polygons.size() )
			{
				smoothPolygon( polygonIndex );
			}
		}
	}

	RemoveUnusedNormals( mesh );
}

u64 ModelOperations::MergeByDistance( PolygonMesh& mesh, float distance, float smoothingAngle )
{
	const float cellSize = Max( distance, 1e-7f );

	// Note: Found in its own and the 26 cells around it
	std::unordered_map<std::array<i64, 3>, std::vector<u32>, CellHasher> keptInCell;
	std::vector<u32>                                                     mergedInto( mesh.positions.size() );
	std::vector<bool>                                                    bTouched( mesh.positions.size(), false );
	u64                                                                  mergedCount = 0;
	for( u32 i = 0; i < mesh.positions.size(); ++i )
	{
		const Vec3&              position = mesh.positions[i];
		const std::array<i64, 3> cell     = GetCell( position, cellSize );

		u32 target = i;
		for( i64 x = -1; x <= 1 && target == i; ++x )
		{
			for( i64 y = -1; y <= 1 && target == i; ++y )
			{
				for( i64 z = -1; z <= 1 && target == i; ++z )
				{
					const auto cellIt = keptInCell.find( { cell[0] + x, cell[1] + y, cell[2] + z } );
					if( cellIt == keptInCell.end() )
						continue;

					for( const u32 kept : cellIt->second )
					{
						if( ( mesh.positions[kept] - position ).LengthSq() <= distance * distance )
						{
							target = kept;
							break;
						}
					}
				}
			}
		}

		mergedInto[i] = target;
		if( target == i )
		{
			keptInCell[cell].push_back( i );
		}
		else
		{
			bTouched[target] = true;
			++mergedCount;
		}
	}

	if( mergedCount == 0 )
		return 0;

	for( PolygonVertex& vertex : mesh.vertices )
	{
		vertex.position = mergedInto[vertex.position];
	}

	// Note: Vertices on the same position as the one before them collapse into it
	for( Polygon& polygon : mesh.polygons )
	{
		std::vector<PolygonVertex> vertices;
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const PolygonVertex& vertex = mesh.vertices[polygon.firstVertex + i];
			if( vertices.empty() || vertices.back().position != vertex.position )
			{
				vertices.push_back( vertex );
			}
		}
		while( vertices.size() > 1 && vertices.front().position == vertices.back().position )
		{
			vertices.pop_back();
		}

		std::copy( vertices.begin(), vertices.end(), mesh.vertices.begin() + polygon.firstVertex );
		polygon.vertexCount = static_cast<u32>( vertices.size() );
	}

	KeepPolygons( mesh, []( const Polygon& polygon ) { return polygon.vertexCount >= 3; } );

	// Note: The seam they closed may now be smooth
	std::vector<u32> touchedPolygons;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			if( bTouched[mesh.vertices[polygon.firstVertex + i].position] )
			{
				touchedPolygons.push_back( polygonIndex );
				break;
			}
		}
	}

	RemoveUnused( mesh );
	if( !touchedPolygons.empty() )
	{
		AutoSmooth( mesh, smoothingAngle, touchedPolygons );
	}
	return mergedCount;
}

u64 ModelOperations::RemoveUnused( PolygonMesh& mesh )
{
	std::vector<bool> bPositionUsed( mesh.positions.size(), false );
	std::vector<bool> bUVUsed( mesh.uvs.size(), false );
	for( const PolygonVertex& vertex : mesh.vertices )
	{
		bPositionUsed[vertex.position] = true;
		if( vertex.uv != PolygonVertex::kNoIndex )
		{
			bUVUsed[vertex.uv] = true;
		}
	}

	const u64              before      = mesh.positions.size() + mesh.uvs.size();
	const std::vector<u32> newPosition = Compact( mesh.positions, bPositionUsed );
	if( !mesh.weights.empty() )
	{
		Compact( mesh.weights, bPositionUsed );
	}
	const std::vector<u32> newUV = Compact( mesh.uvs, bUVUsed );
	for( PolygonVertex& vertex : mesh.vertices )
	{
		vertex.position = newPosition[vertex.position];
		if( vertex.uv != PolygonVertex::kNoIndex )
		{
			vertex.uv = newUV[vertex.uv];
		}
	}

	return before - mesh.positions.size() - mesh.uvs.size() + RemoveUnusedNormals( mesh );
}

u64 ModelOperations::Triangulate( PolygonMesh& mesh, const std::vector<u32>& polygonIndices, std::vector<u32>* outFirstTriangles )
{
	if( outFirstTriangles != nullptr )
	{
		outFirstTriangles->clear();
	}

	std::vector<bool> bCut( mesh.polygons.size(), polygonIndices.empty() );
	for( const u32 polygonIndex : polygonIndices )
	{
		if( polygonIndex < mesh.polygons.size() )
		{
			bCut[polygonIndex] = true;
		}
	}

	std::vector<Polygon>       polygons;
	std::vector<PolygonVertex> vertices;
	u64                        added = 0;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		auto           vertex  = [&]( u32 i ) { return mesh.vertices[polygon.firstVertex + i]; };
		if( !bCut[polygonIndex] || polygon.vertexCount <= 3 )
		{
			Polygon kept     = polygon;
			kept.firstVertex = static_cast<u32>( vertices.size() );
			for( u32 i = 0; i < polygon.vertexCount; ++i )
			{
				vertices.push_back( vertex( i ) );
			}
			polygons.push_back( std::move( kept ) );
			continue;
		}

		if( outFirstTriangles != nullptr )
		{
			outFirstTriangles->push_back( static_cast<u32>( polygons.size() ) );
		}

		// Note: The same fan as PolygonMesh::BuildModelData, so nothing on screen moves
		for( u32 i = 1; i + 1 < polygon.vertexCount; ++i )
		{
			Polygon triangle     = polygon;
			triangle.firstVertex = static_cast<u32>( vertices.size() );
			triangle.vertexCount = 3;
			vertices.insert( vertices.end(), { vertex( 0 ), vertex( i ), vertex( i + 1 ) } );
			polygons.push_back( std::move( triangle ) );
		}
		added += polygon.vertexCount - 3;
	}

	if( added == 0 )
		return 0;

	mesh.polygons = std::move( polygons );
	mesh.vertices = std::move( vertices );
	return added;
}

u64 ModelOperations::MergeFlatFaces( PolygonMesh& mesh, float flatAngle, float smoothingAngle, const std::vector<u32>& polygonIndices, std::vector<u32>* outJoinedPolygons )
{
	if( outJoinedPolygons != nullptr )
	{
		outJoinedPolygons->clear();
	}

	const u32 polygonCount = static_cast<u32>( mesh.polygons.size() );
	auto      getVertex    = [&mesh]( u32 polygonIndex, u32 vertex ) -> const PolygonVertex& {
		const Polygon& polygon = mesh.polygons[polygonIndex];
		return mesh.vertices[polygon.firstVertex + vertex % polygon.vertexCount];
	};

	std::vector<Vec3> polygonNormals( polygonCount );
	for( u32 i = 0; i < polygonCount; ++i )
	{
		polygonNormals[i] = GetPolygonNormal( mesh, mesh.polygons[i] );
	}

	std::unordered_map<u64, std::vector<std::pair<u32, u32>>> polygonsAtSide;
	auto                                                      getSideKey = []( u32 a, u32 b ) { return ( static_cast<u64>( Min( a, b ) ) << 32 ) | Max( a, b ); };
	for( u32 polygonIndex = 0; polygonIndex < polygonCount; ++polygonIndex )
	{
		for( u32 vertex = 0; vertex < mesh.polygons[polygonIndex].vertexCount; ++vertex )
		{
			polygonsAtSide[getSideKey( getVertex( polygonIndex, vertex ).position, getVertex( polygonIndex, vertex + 1 ).position )].push_back( { polygonIndex, vertex } );
		}
	}

	// Note: Only when nothing else uses the side, they run along it in opposite directions, and nothing would show a seam
	const float minimumCosine = cosf( ToRadians( Clamp( flatAngle, 0.0f, 180.0f ) ) ) - 1e-5f;
	auto        canJoin       = [&]( u32 polygon, u32 vertex, u32 other, u32 otherVertex ) {
		const Polygon& a = mesh.polygons[polygon];
		const Polygon& b = mesh.polygons[other];
		if( a.materialSlot != b.materialSlot )
			return false;
		if( Dot( polygonNormals[polygon], polygonNormals[other] ) < minimumCosine )
			return false;

		const PolygonVertex& from      = getVertex( polygon, vertex );
		const PolygonVertex& to        = getVertex( polygon, vertex + 1 );
		const PolygonVertex& otherFrom = getVertex( other, otherVertex );
		const PolygonVertex& otherTo   = getVertex( other, otherVertex + 1 );
		return from.position == otherTo.position && to.position == otherFrom.position && from.uv == otherTo.uv && to.uv == otherFrom.uv;
	};

	// Each group grows from a face one neighbour at a time, keeping its outline, and a face only joins when the
	// outline stays one convex polygon the fan can draw, so a shape that can't be one polygon becomes several
	std::vector<u32>                        groupOf( polygonCount, PolygonVertex::kNoIndex );
	std::vector<std::vector<u32>>           groups;
	std::vector<std::vector<PolygonVertex>> outlines;
	std::vector<u32>                        seeds = polygonIndices;
	if( seeds.empty() )
	{
		for( u32 i = 0; i < polygonCount; ++i )
		{
			seeds.push_back( i );
		}
	}

	for( const u32 seed : seeds )
	{
		if( seed >= polygonCount || groupOf[seed] != PolygonVertex::kNoIndex )
			continue;

		const u32                  group = static_cast<u32>( groups.size() );
		const Polygon&             first = mesh.polygons[seed];
		const PlanarUVMap          uvMap = GetPlanarUVMap( mesh, first );
		std::vector<u32>           members{ seed };
		std::vector<PolygonVertex> outline( mesh.vertices.begin() + first.firstVertex, mesh.vertices.begin() + first.firstVertex + first.vertexCount );
		groupOf[seed] = group;
		for( u64 next = 0; next < members.size(); ++next )
		{
			const u32 polygon = members[next];
			for( u32 vertex = 0; vertex < mesh.polygons[polygon].vertexCount; ++vertex )
			{
				const u32   from    = getVertex( polygon, vertex ).position;
				const u32   to      = getVertex( polygon, vertex + 1 ).position;
				const auto& sharers = polygonsAtSide[getSideKey( from, to )];
				if( sharers.size() != 2 )
					continue;

				// Note: Compared with the first face too, so a gentle curve doesn't creep in
				const auto& [other, otherVertex] = sharers[0].first == polygon ? sharers[1] : sharers[0];
				if( other == polygon || groupOf[other] != PolygonVertex::kNoIndex || !canJoin( polygon, vertex, other, otherVertex ) || Dot( polygonNormals[seed], polygonNormals[other] ) < minimumCosine )
					continue;
				if( !FollowsPlanarUVMap( mesh, uvMap, mesh.polygons[other] ) )
					continue;

				std::vector<PolygonVertex> joined = AddToOutline( mesh, outline, mesh.polygons[other], from, to );
				if( IsConvexOutline( mesh, joined, polygonNormals[seed] ) )
				{
					outline        = std::move( joined );
					groupOf[other] = group;
					members.push_back( other );
				}
			}
		}

		outlines.push_back( members.size() >= 2 ? std::move( outline ) : std::vector<PolygonVertex>() );
		groups.push_back( std::move( members ) );
	}

	// Note: Each joined group goes where its first face was
	std::vector<Polygon>       polygons;
	std::vector<PolygonVertex> vertices;
	std::vector<u32>           joinedPolygons;
	u64                        joinedAway = 0;
	for( u32 polygonIndex = 0; polygonIndex < polygonCount; ++polygonIndex )
	{
		const u32 group = groupOf[polygonIndex];
		if( group != PolygonVertex::kNoIndex && !outlines[group].empty() )
		{
			if( *std::min_element( groups[group].begin(), groups[group].end() ) != polygonIndex )
				continue;

			Polygon joined     = mesh.polygons[polygonIndex];
			joined.firstVertex = static_cast<u32>( vertices.size() );
			joined.vertexCount = static_cast<u32>( outlines[group].size() );
			vertices.insert( vertices.end(), outlines[group].begin(), outlines[group].end() );
			joinedPolygons.push_back( static_cast<u32>( polygons.size() ) );
			polygons.push_back( std::move( joined ) );
			joinedAway += groups[group].size() - 1;
			continue;
		}

		Polygon kept     = mesh.polygons[polygonIndex];
		kept.firstVertex = static_cast<u32>( vertices.size() );
		vertices.insert( vertices.end(), mesh.vertices.begin() + mesh.polygons[polygonIndex].firstVertex, mesh.vertices.begin() + mesh.polygons[polygonIndex].firstVertex + kept.vertexCount );
		polygons.push_back( std::move( kept ) );
	}

	if( joinedAway == 0 )
		return 0;

	mesh.polygons = std::move( polygons );
	mesh.vertices = std::move( vertices );

	// Note: The kept vertices' normals were made for faces now gone, so they get new ones
	if( !mesh.normals.empty() )
	{
		AutoSmooth( mesh, smoothingAngle, joinedPolygons );
	}
	RemoveUnused( mesh );
	if( outJoinedPolygons != nullptr )
	{
		*outJoinedPolygons = joinedPolygons;
	}
	return joinedAway;
}

bool ModelOperations::SetMaterialSlot( PolygonMesh& mesh, u64 subMeshIndex, std::string_view materialSlot )
{
	const std::vector<std::string> slots = mesh.GetMaterialSlots();
	if( subMeshIndex >= slots.size() || slots[subMeshIndex] == materialSlot )
		return false;

	const std::string oldSlot = slots[subMeshIndex];
	for( Polygon& polygon : mesh.polygons )
	{
		if( polygon.materialSlot == oldSlot )
		{
			polygon.materialSlot = std::string( materialSlot );
		}
	}
	return true;
}

void ModelOperations::Transform( ModelAsset& asset, const Matrix44& transform )
{
	// Note: Leave the bone's space, transform in the model's, come back
	for( u32 meshIndex = 0; meshIndex < asset.meshes.size(); ++meshIndex )
	{
		// Note: A bone squashed flat has no space of its own to move its vertices in
		const Matrix44 model = asset.GetMeshMatrix( meshIndex );
		if( !model.IsInvertible() )
			continue;

		asset.meshes[meshIndex].geometry.Transform( model.Inverse() * transform * model );
	}
}

void ModelOperations::FlipFaces( ModelAsset& asset )
{
	for( ModelAsset::Mesh& mesh : asset.meshes )
	{
		FlipFaces( mesh.geometry );
	}
}

void ModelOperations::AutoSmooth( ModelAsset& asset, float smoothingAngle )
{
	for( ModelAsset::Mesh& mesh : asset.meshes )
	{
		AutoSmooth( mesh.geometry, smoothingAngle );
	}
}

u64 ModelOperations::MergeByDistance( ModelAsset& asset, float distance, float smoothingAngle )
{
	u64 merged = 0;
	for( ModelAsset::Mesh& mesh : asset.meshes )
	{
		merged += MergeByDistance( mesh.geometry, distance, smoothingAngle );
	}
	return merged;
}

u64 ModelOperations::RemoveUnused( ModelAsset& asset )
{
	u64 removed = 0;
	for( ModelAsset::Mesh& mesh : asset.meshes )
	{
		removed += RemoveUnused( mesh.geometry );
	}
	return removed;
}

u64 ModelOperations::Triangulate( ModelAsset& asset )
{
	u64 added = 0;
	for( ModelAsset::Mesh& mesh : asset.meshes )
	{
		added += Triangulate( mesh.geometry );
	}
	return added;
}

u64 ModelOperations::MergeFlatFaces( ModelAsset& asset, float flatAngle, float smoothingAngle )
{
	u64 joined = 0;
	for( ModelAsset::Mesh& mesh : asset.meshes )
	{
		joined += MergeFlatFaces( mesh.geometry, flatAngle, smoothingAngle );
	}
	return joined;
}

bool ModelOperations::RenameBone( ModelAsset& asset, u32 bone, std::string_view name )
{
	if( bone >= asset.GetBoneCount() || asset.skeleton.bones[bone].name == name )
		return false;

	asset.skeleton.bones[bone].name = std::string( name );
	for( ModelAsset::Mesh& mesh : asset.meshes )
	{
		if( mesh.bone == bone )
		{
			mesh.name = std::string( name );
		}
	}
	return true;
}

namespace
{
// Note: Up to float rounding, relative to how big the values are
bool IsCloseMatrix( const Matrix44& a, const Matrix44& b )
{
	for( int column = 0; column < 4; ++column )
	{
		const float* aValues = &a.col[column].x;
		const float* bValues = &b.col[column].x;
		for( int row = 0; row < 4; ++row )
		{
			if( fabsf( aValues[row] - bValues[row] ) > 1e-4f * Max( 1.0f, fabsf( aValues[row] ) ) )
				return false;
		}
	}
	return true;
}

// Note: A new key takes the interpolation of its neighbour, false when the key already had that value
bool SetCurveKey( AnimationClip::Curve& curve, i64 time, float value )
{
	auto keyIt = std::lower_bound( curve.keys.begin(), curve.keys.end(), time, []( const AnimationClip::Key& key, i64 value ) { return key.time < value; } );
	if( keyIt != curve.keys.end() && keyIt->time == time )
	{
		const bool bChanged = keyIt->value != value;
		keyIt->value        = value;
		return bChanged;
	}

	AnimationClip::Key        key{ time, value, AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto };
	const AnimationClip::Key* neighbour = keyIt != curve.keys.begin() ? &*( keyIt - 1 ) : ( keyIt != curve.keys.end() ? &*keyIt : nullptr );
	if( neighbour != nullptr )
	{
		key.flags = neighbour->flags;
		key.data  = neighbour->data;
	}
	curve.keys.insert( keyIt, key );
	return true;
}

void ForEachCurve( AnimationClip& clip, u32 bone, const std::function<void( AnimationClip::Curve& )>& edit )
{
	for( AnimationClip::Layer& layer : clip.layers )
	{
		for( AnimationClip::Channel& channel : layer.channels )
		{
			if( bone != ModelAsset::kNoIndex && channel.bone != bone )
				continue;

			for( std::optional<AnimationClip::Curve>& curve : channel.curves )
			{
				if( curve.has_value() )
				{
					edit( *curve );
				}
			}
		}
	}
}

// Note: Where it was bound when it is, bInModel false gives the space below the root matrix like bind matrices
Matrix44 GetBindOrModelMatrix( const ModelAsset& asset, u32 bone, bool bInModel = true )
{
	const bool     bBound = bone < asset.bones.size() && asset.bones[bone].bBound;
	const Matrix44 model  = bBound ? asset.skeleton.rootMatrix * asset.bones[bone].bindMatrix : asset.GetBoneMatrix( bone );
	return bInModel ? model : asset.skeleton.rootMatrix.Inverse() * model;
}

// Note: In degrees turned in that order
Vec3 GetRotationDegrees( const Quat& rotation, EulerOrder order )
{
	return GetEulerDegrees( Transform( Vec3::V_Zero, rotation, Vec3::V_One ).ToMatrix44(), order );
}

void RemapBoneReferences( ModelAsset& asset, const std::vector<u32>& newIndex )
{
	auto remap = [&newIndex]( u32 bone ) { return bone < newIndex.size() ? newIndex[bone] : ModelAsset::kNoIndex; };
	for( ModelAsset::Mesh& mesh : asset.meshes )
	{
		mesh.bone = remap( mesh.bone );

		std::vector<u32>                  newSkinBone( mesh.skin.bones.size(), ModelAsset::kNoIndex );
		std::vector<ModelAsset::SkinBone> bones;
		for( u64 i = 0; i < mesh.skin.bones.size(); ++i )
		{
			ModelAsset::SkinBone bone = mesh.skin.bones[i];
			bone.bone                 = remap( bone.bone );
			if( bone.bone != ModelAsset::kNoIndex )
			{
				newSkinBone[i] = static_cast<u32>( bones.size() );
				bones.push_back( bone );
			}
		}

		if( bones.size() != mesh.skin.bones.size() )
		{
			for( std::vector<VertexWeight>& weights : mesh.geometry.weights )
			{
				float before = 0.0f;
				for( const VertexWeight& weight : weights )
				{
					before += weight.weight;
				}
				std::erase_if( weights, [&newSkinBone]( const VertexWeight& weight ) { return weight.bone >= newSkinBone.size() || newSkinBone[weight.bone] == ModelAsset::kNoIndex; } );

				float after = 0.0f;
				for( VertexWeight& weight : weights )
				{
					weight.bone = newSkinBone[weight.bone];
					after += weight.weight;
				}
				for( VertexWeight& weight : weights )
				{
					weight.weight = after > 0.0f ? weight.weight * before / after : weight.weight;
				}
			}
		}
		mesh.skin.bones = std::move( bones );
	}

	for( AnimationClip& clip : asset.animationLib.clips )
	{
		for( AnimationClip::Layer& layer : clip.layers )
		{
			for( AnimationClip::Channel& channel : layer.channels )
			{
				channel.bone = remap( channel.bone );
			}
			std::erase_if( layer.channels, []( const AnimationClip::Channel& channel ) { return channel.bone == AnimationClip::Channel::kNoBone; } );
		}
	}
}
} // namespace

bool ModelOperations::DeleteBone( ModelAsset& asset, u32 bone )
{
	if( bone >= asset.GetBoneCount() )
		return false;

	std::vector<u32> newIndex( asset.GetBoneCount() );
	for( u32 i = 0; i < newIndex.size(); ++i )
	{
		newIndex[i] = i < bone ? i : ( i == bone ? ModelAsset::kNoIndex : i - 1 );
	}

	// Note: A child takes over its parent's transform, so it stays where it was
	std::vector<BoneData>& bones   = asset.skeleton.bones;
	const BoneData         removed = bones[bone];
	for( BoneData& child : bones )
	{
		if( child.parent == bone )
		{
			child.parent           = removed.parent;
			child.defaultTransform = removed.defaultTransform * child.defaultTransform;
		}
	}
	bones.erase( bones.begin() + bone );
	asset.bones.erase( asset.bones.begin() + bone );
	for( BoneData& other : bones )
	{
		other.parent = other.parent < newIndex.size() ? newIndex[other.parent] : BoneData::kNoParent;
	}

	std::erase_if( asset.meshes, [bone]( const ModelAsset::Mesh& mesh ) { return mesh.bone == bone; } );
	RemapBoneReferences( asset, newIndex );
	return true;
}

bool ModelOperations::SetBoneModelMatrix( ModelAsset& asset, u32 bone, const Matrix44& modelMatrix )
{
	const u64 count = asset.GetBoneCount();
	if( bone >= count || !asset.skeleton.rootMatrix.IsInvertible() )
		return false;

	// Note: Below the root matrix, where bind matrices are
	BoneData&                data         = asset.skeleton.bones[bone];
	ModelAsset::BoneDetails& details      = asset.bones[bone];
	const Matrix44           fromModel    = asset.skeleton.rootMatrix.Inverse();
	const Matrix44           matrix       = fromModel * modelMatrix;
	const Matrix44           parentMatrix = data.parent < count ? fromModel * asset.GetBoneMatrix( data.parent ) : Matrix44();
	const Matrix44           rest         = fromModel * asset.GetBoneMatrix( bone );

	// Note: A bone can't be squashed flat, nor placed inside a parent or a bind matrix that is
	if( !matrix.IsInvertible() || !parentMatrix.IsInvertible() || ( details.bBound && !details.bindMatrix.IsInvertible() ) )
		return false;

	if( !details.bBound || IsCloseMatrix( rest, details.bindMatrix ) )
	{
		data.defaultTransform = ::Transform::FromMatrix44( parentMatrix.Inverse() * matrix );
	}
	if( !details.bBound )
		return true;

	// Note: The bone and everything under it move from where they were bound by the same matrix
	const Matrix44    move = matrix * details.bindMatrix.Inverse();
	std::vector<bool> bMoves( count, false );
	for( u64 i = 0; i < count; ++i )
	{
		u32 ancestor = static_cast<u32>( i );
		for( u64 steps = 0; ancestor < count && steps <= count; ++steps )
		{
			if( ancestor == bone )
			{
				bMoves[i] = true;
				break;
			}
			ancestor = asset.skeleton.bones[ancestor].parent;
		}
	}

	for( u64 i = 0; i < count; ++i )
	{
		if( bMoves[i] && asset.bones[i].bBound )
		{
			asset.bones[i].bindMatrix = move * asset.bones[i].bindMatrix;
		}
	}

	// Note: Where the mesh was bound stays, only the bone it is seen from moves
	for( ModelAsset::Mesh& mesh : asset.meshes )
	{
		for( ModelAsset::SkinBone& skinBone : mesh.skin.bones )
		{
			// Note: A bone bound squashed flat has no space to see the mesh from, it is left as read
			if( skinBone.bone < count && bMoves[skinBone.bone] && skinBone.boneBindMatrix.IsInvertible() )
			{
				const Matrix44 meshPlace = skinBone.boneBindMatrix * skinBone.meshBindMatrix;
				skinBone.boneBindMatrix  = move * skinBone.boneBindMatrix;
				skinBone.meshBindMatrix  = skinBone.boneBindMatrix.Inverse() * meshPlace;
			}
		}
	}
	return true;
}

u32 ModelOperations::AddBone( ModelAsset& asset, u32 parent, const Matrix44& modelMatrix )
{
	const u64 count = asset.GetBoneCount();
	if( parent != ModelAsset::kNoIndex && parent >= count )
		return ModelAsset::kNoIndex;

	// Note: Bone, Bone.001, Bone.002 like Blender
	std::string name = "Bone";
	for( int number = 1; asset.FindBone( name ) != ModelAsset::kNoIndex; ++number )
	{
		char suffix[16] = {};
		std::snprintf( suffix, sizeof( suffix ), ".%03d", number );
		name = std::string( "Bone" ) + suffix;
	}

	const Matrix44 parentShown = parent < count ? GetBindOrModelMatrix( asset, parent ) : asset.skeleton.rootMatrix;
	const bool     bBound      = parent < count ? asset.bones[parent].bBound : std::any_of( asset.bones.begin(), asset.bones.end(), []( const ModelAsset::BoneDetails& details ) { return details.bBound; } );
	if( !parentShown.IsInvertible() || ( bBound && !asset.skeleton.rootMatrix.IsInvertible() ) )
		return ModelAsset::kNoIndex;

	const u32 bone = asset.AddBone( name, parent, ::Transform::FromMatrix44( parentShown.Inverse() * modelMatrix ), true );
	if( bBound )
	{
		asset.bones[bone].bBound     = true;
		asset.bones[bone].bindMatrix = asset.skeleton.rootMatrix.Inverse() * modelMatrix;
	}
	return bone;
}

bool ModelOperations::SetBoneWeight( ModelAsset& asset, u32 meshIndex, const std::vector<u32>& positions, u32 bone, float weight )
{
	if( meshIndex >= asset.meshes.size() || bone >= asset.GetBoneCount() )
		return false;

	ModelAsset::Mesh& mesh     = asset.meshes[meshIndex];
	PolygonMesh&      geometry = mesh.geometry;
	weight                     = Clamp( weight, 0.0f, 1.0f );

	// Note: Only added to the skin when the weight puts the bone on something
	u32 skinBone = ModelAsset::kNoIndex;
	for( u32 i = 0; i < mesh.skin.bones.size(); ++i )
	{
		skinBone = mesh.skin.bones[i].bone == bone ? i : skinBone;
	}
	if( skinBone == ModelAsset::kNoIndex )
	{
		// Note: A bone squashed flat has no space to bind the mesh in
		const Matrix44 boneBind = GetBindOrModelMatrix( asset, bone, false );
		if( weight <= 0.0f || positions.empty() || !boneBind.IsInvertible() )
			return false;

		// Note: Where the mesh was bound, from a bone already in the skin, or else where it is
		const std::vector<ModelAsset::SkinBone>& bound     = mesh.skin.bones;
		const Matrix44                           meshPlace = !bound.empty() ? bound[0].boneBindMatrix * bound[0].meshBindMatrix : GetBindOrModelMatrix( asset, mesh.bone, false );
		ModelAsset::SkinBone                     added;
		added.bone           = bone;
		added.boneBindMatrix = boneBind;
		added.meshBindMatrix = boneBind.Inverse() * meshPlace;
		mesh.skin.bones.push_back( added );
		skinBone = static_cast<u32>( mesh.skin.bones.size() - 1 );
	}

	if( geometry.weights.size() < geometry.positions.size() )
	{
		geometry.weights.resize( geometry.positions.size() );
	}

	bool bChanged = false;
	for( const u32 position : positions )
	{
		if( position >= geometry.weights.size() )
			continue;

		std::vector<VertexWeight>&      weights = geometry.weights[position];
		const std::vector<VertexWeight> before  = weights;
		std::erase_if( weights, [skinBone]( const VertexWeight& entry ) { return entry.bone == skinBone; } );

		float others = 0.0f;
		for( const VertexWeight& entry : weights )
		{
			others += entry.weight;
		}
		if( others > 0.0f )
		{
			for( VertexWeight& entry : weights )
			{
				entry.weight *= ( 1.0f - weight ) / others;
			}
		}
		if( weight > 0.0f )
		{
			weights.push_back( VertexWeight{ skinBone, weight } );
		}
		std::erase_if( weights, []( const VertexWeight& entry ) { return entry.weight <= 0.0f; } );
		bChanged |= !( weights == before );
	}
	return bChanged;
}

bool ModelOperations::NormalizeWeights( ModelAsset& asset, u32 meshIndex, const std::vector<u32>& positions )
{
	if( meshIndex >= asset.meshes.size() )
		return false;

	PolygonMesh& geometry = asset.meshes[meshIndex].geometry;
	bool         bChanged = false;
	for( const u32 position : positions )
	{
		if( position >= geometry.weights.size() )
			continue;

		std::vector<VertexWeight>&      weights = geometry.weights[position];
		const std::vector<VertexWeight> before  = weights;
		std::erase_if( weights, []( const VertexWeight& entry ) { return entry.weight <= 0.0f; } );
		float total = 0.0f;
		for( const VertexWeight& entry : weights )
		{
			total += entry.weight;
		}
		for( VertexWeight& entry : weights )
		{
			entry.weight /= total;
		}
		bChanged |= !( weights == before );
	}
	return bChanged;
}

bool ModelOperations::KeyBoneTransform( ModelAsset& asset, u64 clipIndex, u32 bone, i64 time, const ::Transform& local, bool bKeyAll )
{
	std::vector<AnimationClip>& clips = asset.animationLib.clips;
	if( clipIndex >= clips.size() || bone >= asset.GetBoneCount() )
		return false;

	AnimationClip& clip = clips[clipIndex];
	if( clip.layers.empty() )
	{
		clip.layers.push_back( AnimationClip::Layer{ "BaseLayer" } );
	}

	// Note: Keys go in the first layer, a rotation keeps the order it is animated in there, a new one turns in XYZ
	std::vector<AnimationClip::Channel>& channels    = clip.layers[0].channels;
	auto                                 findChannel = [&channels, bone]( AnimationClip::Target target ) {
		return std::find_if( channels.begin(), channels.end(), [bone, target]( const AnimationClip::Channel& channel ) { return channel.bone == bone && channel.target == target; } );
	};
	const auto       rotationIt = findChannel( AnimationClip::Target::Rotation );
	const EulerOrder order      = rotationIt != channels.end() ? rotationIt->rotationOrder : EulerOrder::XYZ;

	// Note: Its rest with its channels on top, as sampling poses it
	const ::Transform& rest          = asset.skeleton.bones[bone].defaultTransform;
	const Vec3         restValues[3] = { rest.position, GetRotationDegrees( rest.rotation, order ), rest.scale };
	Vec3               current[3]    = { restValues[0], restValues[1], restValues[2] };
	for( const AnimationClip::Layer& layer : clip.layers )
	{
		for( const AnimationClip::Channel& channel : layer.channels )
		{
			if( channel.bone != bone )
				continue;

			const Vec3 value = channel.Sample( time );
			const bool bTurn = channel.target == AnimationClip::Target::Rotation && channel.rotationOrder != order;

			current[static_cast<int>( channel.target )] = bTurn ? GetEulerDegrees( MakeEulerRotation( value, channel.rotationOrder ), order ) : value;
		}
	}
	Vec3 wanted[3] = { local.position, GetRotationDegrees( local.rotation, order ), local.scale };

	// Note: The nearest whole number of turns from where it was, so the key doesn't spin the long way
	float*       wantedAngles  = &wanted[1].x;
	const float* currentAngles = &current[1].x;
	for( int axis = 0; axis < 3; ++axis )
	{
		wantedAngles[axis] -= 360.0f * roundf( ( wantedAngles[axis] - currentAngles[axis] ) / 360.0f );
	}

	bool bChanged = false;
	for( int target = 0; target < 3; ++target )
	{
		const float* from  = &current[target].x;
		const float* to    = &wanted[target].x;
		bool         bSame = true;
		for( int axis = 0; axis < 3; ++axis )
		{
			bSame = bSame && fabsf( to[axis] - from[axis] ) <= 1e-4f * Max( 1.0f, fabsf( from[axis] ) );
		}
		if( bSame && !bKeyAll )
			continue;

		// Note: A new channel holds the rest where it has no curve
		auto channelIt = findChannel( static_cast<AnimationClip::Target>( target ) );
		if( channelIt == channels.end() )
		{
			AnimationClip::Channel channel;
			channel.bone          = bone;
			channel.target        = static_cast<AnimationClip::Target>( target );
			channel.rotationOrder = order;
			channel.defaultValue  = restValues[target];
			channels.push_back( channel );
			channelIt = channels.end() - 1;
		}

		for( int axis = 0; axis < 3; ++axis )
		{
			std::optional<AnimationClip::Curve>& curve = channelIt->curves[axis];
			if( !curve.has_value() )
			{
				curve               = AnimationClip::Curve();
				curve->defaultValue = ( &channelIt->defaultValue.x )[axis];
				if( time != clip.start )
				{
					curve->keys.push_back( AnimationClip::Key{ clip.start, from[axis], AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto } );
				}
			}
			bChanged |= SetCurveKey( *curve, time, to[axis] );
		}
	}
	return bChanged;
}

std::vector<i64> ModelOperations::GetKeyTimes( const AnimationClip& clip, u32 bone )
{
	std::set<i64> times;
	for( const AnimationClip::Layer& layer : clip.layers )
	{
		for( const AnimationClip::Channel& channel : layer.channels )
		{
			if( bone != ModelAsset::kNoIndex && channel.bone != bone )
				continue;

			for( const std::optional<AnimationClip::Curve>& curve : channel.curves )
			{
				for( const AnimationClip::Key& key : curve.has_value() ? curve->keys : std::vector<AnimationClip::Key>() )
				{
					times.insert( key.time );
				}
			}
		}
	}
	return std::vector<i64>( times.begin(), times.end() );
}

bool ModelOperations::DeleteKeys( ModelAsset& asset, u64 clipIndex, u32 bone, i64 time )
{
	if( clipIndex >= asset.animationLib.clips.size() )
		return false;

	bool bChanged = false;
	ForEachCurve( asset.animationLib.clips[clipIndex], bone, [time, &bChanged]( AnimationClip::Curve& curve ) {
		const u64 count = curve.keys.size();
		std::erase_if( curve.keys, [time]( const AnimationClip::Key& key ) { return key.time == time; } );
		bChanged |= curve.keys.size() != count;
	} );
	return bChanged;
}

bool ModelOperations::MoveKeys( ModelAsset& asset, u64 clipIndex, u32 bone, i64 from, i64 to )
{
	if( clipIndex >= asset.animationLib.clips.size() || from == to )
		return false;

	bool bChanged = false;
	ForEachCurve( asset.animationLib.clips[clipIndex], bone, [from, to, &bChanged]( AnimationClip::Curve& curve ) {
		auto keyIt = std::find_if( curve.keys.begin(), curve.keys.end(), [from]( const AnimationClip::Key& key ) { return key.time == from; } );
		if( keyIt == curve.keys.end() )
			return;

		AnimationClip::Key moved = *keyIt;
		moved.time               = to;
		std::erase_if( curve.keys, [from, to]( const AnimationClip::Key& key ) { return key.time == from || key.time == to; } );
		curve.keys.insert( std::upper_bound( curve.keys.begin(), curve.keys.end(), to, []( i64 time, const AnimationClip::Key& key ) { return time < key.time; } ), moved );
		bChanged = true;
	} );
	return bChanged;
}

u32 ModelOperations::SplitSubMesh( ModelAsset& asset, u32 meshIndex, u64 subMeshIndex )
{
	if( meshIndex >= asset.meshes.size() || asset.meshes[meshIndex].bone >= asset.GetBoneCount() )
		return ModelAsset::kNoIndex;

	const ModelAsset::Mesh&        source = asset.meshes[meshIndex];
	const std::vector<std::string> slots  = source.geometry.GetMaterialSlots();
	if( subMeshIndex >= slots.size() || slots.size() < 2 )
		return ModelAsset::kNoIndex;

	// Note: Both keep every stream, then each drops what it no longer uses
	const std::string slot = slots[subMeshIndex];
	ModelAsset::Mesh  split;
	split.name     = source.name + "_" + ( slot.empty() ? std::string( "default" ) : slot );
	split.geometry = source.geometry;
	split.skin     = source.skin;
	KeepPolygons( split.geometry, [&slot]( const Polygon& polygon ) { return polygon.materialSlot == slot; } );
	KeepPolygons( asset.meshes[meshIndex].geometry, [&slot]( const Polygon& polygon ) { return polygon.materialSlot != slot; } );
	RemoveUnused( split.geometry );
	RemoveUnused( asset.meshes[meshIndex].geometry );

	// Note: Where the mesh's bone is and bound as it was
	const u32                     sourceBone = asset.meshes[meshIndex].bone;
	const BoneData                bone       = asset.skeleton.bones[sourceBone];
	const ModelAsset::BoneDetails details    = asset.bones[sourceBone];
	split.bone                               = asset.AddBone( split.name, bone.parent, bone.defaultTransform );
	asset.bones[split.bone]                  = details;
	asset.meshes.push_back( std::move( split ) );

	// Note: Its keys too, so it moves as the mesh did
	const u32 added = static_cast<u32>( asset.GetBoneCount() - 1 );
	for( AnimationClip& clip : asset.animationLib.clips )
	{
		for( AnimationClip::Layer& layer : clip.layers )
		{
			std::vector<AnimationClip::Channel> copies;
			for( const AnimationClip::Channel& channel : layer.channels )
			{
				if( channel.bone == sourceBone )
				{
					copies.push_back( channel );
					copies.back().bone = added;
				}
			}
			layer.channels.insert( layer.channels.end(), copies.begin(), copies.end() );
		}
	}
	return added;
}
