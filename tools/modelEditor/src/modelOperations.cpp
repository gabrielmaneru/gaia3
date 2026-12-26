#include "modelOperations.h"

#include "curveOperations.h"

#include <core/animation/animPose.h>
#include <core/animation/clipSampling.h>
#include <core/math/boundingBox.h>
#include <core/math/conversions.h>
#include <core/math/geometry/polygon.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/model/dofData.h>
#include <core/model/skeleton.h>

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace
{
// Note: Gives name, name.001, name.002... like Blender
std::string GetUniqueName( std::string_view name, const std::function<bool( std::string_view )>& isTakenFn )
{
	std::string unique( name );
	for( int number = 1; isTakenFn( unique ); ++number )
	{
		char suffix[16] = {};
		std::snprintf( suffix, sizeof( suffix ), ".%03d", number );
		unique = std::string( name ) + suffix;
	}
	return unique;
}

std::string GetUniqueBoneName( const ModelSource& source, std::string_view name )
{
	return GetUniqueName( name, [&source]( std::string_view other ) { return source.FindBone( other ) != ModelSource::kNoIndex; } );
}

std::vector<Vec3> GetPolygonPoints( const PolygonMesh& mesh, const Polygon& polygon )
{
	std::vector<Vec3> points;
	for( u32 i = 0; i < polygon.vertexCount; ++i )
	{
		points.push_back( mesh.positions[mesh.vertices[polygon.firstVertex + i].position] );
	}
	return points;
}

Vec3 GetPolygonNormal( const PolygonMesh& mesh, const Polygon& polygon )
{
	return ::GetPolygonNormal( GetPolygonPoints( mesh, polygon ) );
}

// Note: The angle of the polygon at the vertex, in radians
float GetVertexAngle( const PolygonMesh& mesh, const Polygon& polygon, u32 vertex )
{
	auto pointAt = [&]( u32 offset ) { return mesh.positions[mesh.vertices[polygon.firstVertex + ( vertex + offset ) % polygon.vertexCount].position]; };
	return GetCornerAngle( pointAt( polygon.vertexCount - 1 ), pointAt( 0 ), pointAt( 1 ) );
}
// Note: Joins the polygon to the outline along the side from-to. When they share more sides, the outline folds over them, and this removes the
// folds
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

	// Note: A vertex with the same position before and after it is the tip of a fold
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

// Note: Straight vertices are allowed, and repeated positions aren't
bool IsConvexOutline( const PolygonMesh& mesh, const std::vector<PolygonVertex>& outline, const Vec3& normal )
{
	std::unordered_set<u32> positions;
	std::vector<Vec3>       points;
	for( const PolygonVertex& vertex : outline )
	{
		if( !positions.insert( vertex.position ).second )
			return false;

		points.push_back( mesh.positions[vertex.position] );
	}
	return IsConvexPolygon( points, normal );
}

// Note: How a flat face maps positions to UVs. Faces can only join when they share the same map, or the texture would change
struct PlanarUVMap
{
	bool bUsable = false;
	bool bHasUVs = false;
	Vec3 origin  = Vec3::V_Zero;
	Vec3 edge1   = Vec3::V_Zero;
	Vec3 edge2   = Vec3::V_Zero;

	std::array<Vec2, 3> uvs;
};

// Note: Uses the vertices 0 and 1, and the first one after them that isn't on the same line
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
		Vec2 unused;
		map.edge2 = mesh.positions[vertex( i ).position] - map.origin;
		if( !GetPlanarCoordinates( map.origin, map.edge1, map.edge2, map.origin, unused ) )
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

// Note: Has some tolerance, as files often write UVs with four decimals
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

		// Note: Finds the position as weights of the two edges, and the UV should have the same weights
		Vec2 along;
		GetPlanarCoordinates( map.origin, map.edge1, map.edge2, mesh.positions[vertex.position], along );
		const Vec2 error = map.uvs[0] + ( map.uvs[1] - map.uvs[0] ) * Scalar( along.x ) + ( map.uvs[2] - map.uvs[0] ) * Scalar( along.y ) - mesh.uvs[vertex.uv];
		if( error.LengthSq() > 2e-3f * 2e-3f )
			return false;
	}
	return true;
}
// Note: Compares the exact bits, so that equal normals share one entry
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

// Note: Removes the values that aren't used. Returns the new index of each one, or kNoIndex when it was removed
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

// Note: Removes the vertices that have the same position as the one before them, and the faces that are left with less than three
void CollapseRepeatedVertices( PolygonMesh& mesh )
{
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

		polygon.vertexCount = static_cast<u32>( vertices.size() );
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			mesh.vertices[polygon.firstVertex + i] = vertices[i];
		}
	}

	KeepPolygons( mesh, []( const Polygon& polygon ) { return polygon.vertexCount >= 3; } );
}

std::vector<u32> GetPolygonsUsing( const PolygonMesh& mesh, const std::vector<bool>& bPositions )
{
	std::vector<u32> polygons;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			if( bPositions[mesh.vertices[polygon.firstVertex + i].position] )
			{
				polygons.push_back( polygonIndex );
				break;
			}
		}
	}
	return polygons;
}

// Note: Removes the candidates that no face uses anymore. Other loose vertices stay. Returns the new index of each position
std::vector<u32> RemoveLeftPositions( PolygonMesh& mesh, const std::vector<bool>& bCandidates )
{
	std::vector<bool> bKeep( mesh.positions.size(), true );
	for( u64 i = 0; i < bKeep.size(); ++i )
	{
		bKeep[i] = !bCandidates[i];
	}
	for( const PolygonVertex& vertex : mesh.vertices )
	{
		bKeep[vertex.position] = true;
	}

	const std::vector<u32> newPosition = Compact( mesh.positions, bKeep );
	if( !mesh.weights.empty() )
	{
		Compact( mesh.weights, bKeep );
	}

	std::vector<bool> bUVUsed( mesh.uvs.size(), false );
	for( PolygonVertex& vertex : mesh.vertices )
	{
		vertex.position = newPosition[vertex.position];
		if( vertex.uv != PolygonVertex::kNoIndex )
		{
			bUVUsed[vertex.uv] = true;
		}
	}
	const std::vector<u32> newUV = Compact( mesh.uvs, bUVUsed );
	for( PolygonVertex& vertex : mesh.vertices )
	{
		if( vertex.uv != PolygonVertex::kNoIndex )
		{
			vertex.uv = newUV[vertex.uv];
		}
	}
	RemoveUnusedNormals( mesh );
	return newPosition;
}

// Note: Removes the marked faces, and the positions that only they used
bool DeleteMarkedPolygons( PolygonMesh& mesh, const std::vector<bool>& bDelete, std::vector<bool> bCandidates )
{
	bool bAny = false;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		if( !bDelete[polygonIndex] )
			continue;

		bAny                   = true;
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			bCandidates[mesh.vertices[polygon.firstVertex + i].position] = true;
		}
	}

	// Note: KeepPolygons goes over the polygons in order, so counting gives the index of each one
	u32 next = 0;
	KeepPolygons( mesh, [&bDelete, &next]( const Polygon& ) { return !bDelete[next++]; } );
	const u64 before = mesh.positions.size();
	RemoveLeftPositions( mesh, bCandidates );
	return bAny || mesh.positions.size() != before;
}

// Note: The average weight of each bone over the positions, scaled to add up to 1
std::vector<VertexWeight> AverageWeights( const PolygonMesh& mesh, const std::vector<u32>& positions )
{
	std::vector<VertexWeight> average;
	float                     total = 0.0f;
	for( const u32 position : positions )
	{
		for( const VertexWeight& weight : mesh.weights[position] )
		{
			auto weightIt = std::find_if( average.begin(), average.end(), [&weight]( const VertexWeight& other ) { return other.bone == weight.bone; } );
			if( weightIt == average.end() )
			{
				average.push_back( VertexWeight{ weight.bone, 0.0f } );
				weightIt = average.end() - 1;
			}
			weightIt->weight += weight.weight;
			total += weight.weight;
		}
	}
	for( VertexWeight& weight : average )
	{
		weight.weight = total > 0.0f ? weight.weight / total : 0.0f;
	}
	return average;
}
} // namespace

std::vector<PolygonEdge> ModelOperations::GetEdges( const PolygonMesh& mesh )
{
	std::vector<PolygonEdge> edges;
	std::unordered_set<u64>  seen;
	for( const Polygon& polygon : mesh.polygons )
	{
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const u32 from = mesh.vertices[polygon.firstVertex + i].position;
			const u32 to   = mesh.vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position;

			// Note: A side between a position and itself has no length
			if( from == to )
				continue;

			const PolygonEdge edge{ Min( from, to ), Max( from, to ) };
			if( seen.insert( ( static_cast<u64>( edge.a ) << 32 ) | edge.b ).second )
			{
				edges.push_back( edge );
			}
		}
	}
	return edges;
}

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

	// Note: Only computes the normals of the polygons around the smoothed ones, so smoothing a few faces is fast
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

	// Note: The small tolerance includes the polygons that are exactly at the limit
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

			// Note: When the normals of the faces cancel out, uses the one of this face, and up when it has none
			Vec3 normal = NormalizeSafe( sum );
			if( normal.IsZero() )
			{
				normal = NormalizeSafe( polygonNormals[polygonIndex] );
			}
			if( normal.IsZero() )
			{
				normal = Vec3::V_Up;
			}

			// Note: Equal normals share one entry, like in OBJ files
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

u64 ModelOperations::MergeByDistance( PolygonMesh& mesh, float distance, float smoothingAngle, const std::vector<u32>& positions )
{
	const float       cellSize = Max( distance, eps_6 );
	std::vector<bool> bListed( mesh.positions.size(), positions.empty() );
	for( const u32 position : positions )
	{
		if( position < bListed.size() )
		{
			bListed[position] = true;
		}
	}

	// Note: Looks in the cell of the position and in the 26 around it
	std::unordered_map<std::array<i64, 3>, std::vector<u32>, CellHasher> keptInCell;
	std::vector<u32>                                                     mergedInto( mesh.positions.size() );
	std::vector<bool>                                                    bTouched( mesh.positions.size(), false );
	u64                                                                  mergedCount = 0;
	for( u32 i = 0; i < mesh.positions.size(); ++i )
	{
		const Vec3&              position = mesh.positions[i];
		const std::array<i64, 3> cell     = GetCell( position, cellSize );
		mergedInto[i]                     = i;
		if( !bListed[i] )
			continue;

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

	CollapseRepeatedVertices( mesh );

	// Note: The faces at both sides of a closed seam can now be smooth
	const std::vector<u32> touchedPolygons = GetPolygonsUsing( mesh, bTouched );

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

		// Note: Uses the same triangles as PolygonMesh::BuildDrawData, so the model looks the same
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

	// Note: Two faces can join when they are flat together, only they use the side, in opposite directions, and there is no seam of material or UVs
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

	// Each group starts with a face and adds its neighbors one at a time, updating its outline. A face only joins when the outline is still a
	// convex polygon, which can be drawn as a fan. So a shape that can't be one polygon ends up as several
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

				// Note: Also compares with the first face, so a gentle curve doesn't become one face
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

	// Note: Each joined face takes the place of the first face of its group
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

	// Note: The normals of these vertices were made for faces that don't exist anymore, so they are made again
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

bool ModelOperations::DeleteFaces( PolygonMesh& mesh, const std::vector<u32>& polygonIndices )
{
	std::vector<bool> bDelete( mesh.polygons.size(), false );
	for( const u32 polygonIndex : polygonIndices )
	{
		if( polygonIndex < mesh.polygons.size() )
		{
			bDelete[polygonIndex] = true;
		}
	}
	return DeleteMarkedPolygons( mesh, bDelete, std::vector<bool>( mesh.positions.size(), false ) );
}

bool ModelOperations::DeleteEdges( PolygonMesh& mesh, const std::vector<PolygonEdge>& edges )
{
	std::set<std::pair<u32, u32>> deleted;
	for( const PolygonEdge& edge : edges )
	{
		deleted.insert( { Min( edge.a, edge.b ), Max( edge.a, edge.b ) } );
	}

	std::vector<bool> bDelete( mesh.polygons.size(), false );
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 i = 0; i < polygon.vertexCount && !bDelete[polygonIndex]; ++i )
		{
			const u32 from        = mesh.vertices[polygon.firstVertex + i].position;
			const u32 to          = mesh.vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position;
			bDelete[polygonIndex] = deleted.contains( { Min( from, to ), Max( from, to ) } );
		}
	}
	return DeleteMarkedPolygons( mesh, bDelete, std::vector<bool>( mesh.positions.size(), false ) );
}

bool ModelOperations::DeleteVertices( PolygonMesh& mesh, const std::vector<u32>& positions )
{
	std::vector<bool> bSelected( mesh.positions.size(), false );
	for( const u32 position : positions )
	{
		if( position < mesh.positions.size() )
		{
			bSelected[position] = true;
		}
	}

	std::vector<bool> bDelete( mesh.polygons.size(), false );
	for( const u32 polygonIndex : GetPolygonsUsing( mesh, bSelected ) )
	{
		bDelete[polygonIndex] = true;
	}
	return DeleteMarkedPolygons( mesh, bDelete, bSelected );
}

bool ModelOperations::MergeVertices( PolygonMesh& mesh, const std::vector<u32>& positions, bool bCollapse, float smoothingAngle )
{
	std::vector<bool> bSelected( mesh.positions.size(), false );
	for( const u32 position : positions )
	{
		if( position < mesh.positions.size() )
		{
			bSelected[position] = true;
		}
	}

	// Note: With bCollapse, each group of selected positions that edges join goes to its own middle, like Merge in Blender
	std::vector<u32> group( mesh.positions.size() );
	for( u32 i = 0; i < group.size(); ++i )
	{
		group[i] = i;
	}
	std::function<u32( u32 )> findGroup = [&]( u32 position ) { return group[position] == position ? position : group[position] = findGroup( group[position] ); };
	u32                       first     = PolygonVertex::kNoIndex;
	for( u32 position = 0; position < bSelected.size(); ++position )
	{
		if( bSelected[position] && first == PolygonVertex::kNoIndex )
		{
			first = position;
		}
		if( bSelected[position] && !bCollapse )
		{
			group[position] = first;
		}
	}
	if( bCollapse )
	{
		for( const PolygonEdge& edge : ModelOperations::GetEdges( mesh ) )
		{
			if( bSelected[edge.a] && bSelected[edge.b] )
			{
				group[findGroup( edge.b )] = findGroup( edge.a );
			}
		}
	}

	std::unordered_map<u32, std::vector<u32>> members;
	for( u32 position = 0; position < bSelected.size(); ++position )
	{
		if( bSelected[position] )
		{
			members[findGroup( position )].push_back( position );
		}
	}

	std::vector<u32>  mergedInto( mesh.positions.size() );
	std::vector<bool> bTouched( mesh.positions.size(), false );
	bool              bAny = false;
	for( u32 i = 0; i < mergedInto.size(); ++i )
	{
		mergedInto[i] = i;
	}
	for( const auto& [target, groupPositions] : members )
	{
		if( groupPositions.size() < 2 )
			continue;

		std::vector<Vec3> points;
		for( const u32 position : groupPositions )
		{
			points.push_back( mesh.positions[position] );
			mergedInto[position] = target;
		}
		mesh.positions[target] = GetCentroid( points );
		if( !mesh.weights.empty() )
		{
			mesh.weights[target] = AverageWeights( mesh, groupPositions );
		}
		bTouched[target] = true;
		bAny             = true;
	}
	if( !bAny )
		return false;

	for( PolygonVertex& vertex : mesh.vertices )
	{
		vertex.position = mergedInto[vertex.position];
	}
	CollapseRepeatedVertices( mesh );
	const std::vector<u32> touchedPolygons = GetPolygonsUsing( mesh, bTouched );
	RemoveLeftPositions( mesh, bSelected );
	AutoSmooth( mesh, smoothingAngle, touchedPolygons );
	return true;
}

bool ModelOperations::ExtrudeFaces( PolygonMesh& mesh, const std::vector<u32>& polygonIndices, bool bIndividual, float smoothingAngle, std::vector<u32>& outMovedPositions )
{
	outMovedPositions.clear();
	std::vector<bool> bSelected( mesh.polygons.size(), false );
	for( const u32 polygonIndex : polygonIndices )
	{
		if( polygonIndex < mesh.polygons.size() )
		{
			bSelected[polygonIndex] = true;
		}
	}

	// Note: A side is on the border of the region when no other selected face has it in the opposite direction
	std::set<std::pair<u32, u32>> selectedSides;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 i = 0; bSelected[polygonIndex] && i < polygon.vertexCount; ++i )
		{
			selectedSides.insert( { mesh.vertices[polygon.firstVertex + i].position, mesh.vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position } );
		}
	}

	// Note: Each selected face gets copies of its positions to move. The faces share the copies, unless bIndividual
	const u64                    oldCount = mesh.positions.size();
	std::vector<bool>            bOld( oldCount, false );
	std::unordered_map<u32, u32> regionCopies;
	std::vector<Polygon>         sides;
	std::vector<PolygonVertex>   sideVertices;
	const u32                    firstSideVertex = static_cast<u32>( mesh.vertices.size() );
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		if( !bSelected[polygonIndex] )
			continue;

		std::unordered_map<u32, u32>  faceCopies;
		std::unordered_map<u32, u32>& copies = bIndividual ? faceCopies : regionCopies;
		auto                          copyOf = [&]( u32 position ) {
			const auto [copyIt, bNew] = copies.try_emplace( position, static_cast<u32>( mesh.positions.size() ) );
			if( bNew )
			{
				mesh.positions.push_back( mesh.positions[position] );
				if( !mesh.weights.empty() )
				{
					mesh.weights.push_back( mesh.weights[position] );
				}
				outMovedPositions.push_back( copyIt->second );
			}
			return copyIt->second;
		};

		// Note: Each side quad goes along the old edge and comes back along the moved one, so it faces out like the faces around
		const Polygon                    polygon = mesh.polygons[polygonIndex];
		const std::vector<PolygonVertex> old( mesh.vertices.begin() + polygon.firstVertex, mesh.vertices.begin() + polygon.firstVertex + polygon.vertexCount );
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const PolygonVertex& a = old[i];
			const PolygonVertex& b = old[( i + 1 ) % polygon.vertexCount];
			bOld[a.position]       = true;
			if( !bIndividual && selectedSides.contains( { b.position, a.position } ) )
				continue;

			Polygon side;
			side.firstVertex  = firstSideVertex + static_cast<u32>( sideVertices.size() );
			side.vertexCount  = 4;
			side.materialSlot = polygon.materialSlot;
			sideVertices.push_back( { a.position, a.uv, PolygonVertex::kNoIndex } );
			sideVertices.push_back( { b.position, b.uv, PolygonVertex::kNoIndex } );
			sideVertices.push_back( { copyOf( b.position ), b.uv, PolygonVertex::kNoIndex } );
			sideVertices.push_back( { copyOf( a.position ), a.uv, PolygonVertex::kNoIndex } );
			sides.push_back( side );
		}
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			mesh.vertices[polygon.firstVertex + i].position = copyOf( old[i].position );
		}
	}
	if( outMovedPositions.empty() )
		return false;

	const u32 firstSide = static_cast<u32>( mesh.polygons.size() );
	mesh.vertices.insert( mesh.vertices.end(), sideVertices.begin(), sideVertices.end() );
	mesh.polygons.insert( mesh.polygons.end(), sides.begin(), sides.end() );

	// Note: The positions inside the region aren't used anymore, so they are removed
	bOld.resize( mesh.positions.size(), false );
	const std::vector<u32> newPosition = RemoveLeftPositions( mesh, bOld );
	for( u32& position : outMovedPositions )
	{
		position = newPosition[position];
	}

	std::vector<u32> smoothed;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		if( polygonIndex >= firstSide || bSelected[polygonIndex] )
		{
			smoothed.push_back( polygonIndex );
		}
	}
	AutoSmooth( mesh, smoothingAngle, smoothed );
	return true;
}

namespace
{
std::vector<VertexWeight> BlendWeights( const std::vector<VertexWeight>& from, const std::vector<VertexWeight>& to, float t )
{
	std::vector<VertexWeight> blended;
	auto                      add = [&blended]( const VertexWeight& weight, float share ) {
		auto it = std::find_if( blended.begin(), blended.end(), [&weight]( const VertexWeight& entry ) { return entry.bone == weight.bone; } );
		if( it == blended.end() )
		{
			blended.push_back( { weight.bone, weight.weight * share } );
		}
		else
		{
			it->weight += weight.weight * share;
		}
	};
	for( const VertexWeight& weight : from )
	{
		add( weight, 1.0f - t );
	}
	for( const VertexWeight& weight : to )
	{
		add( weight, t );
	}
	return blended;
}

// Note: Returns 0 when the cut crosses the first and third sides of the quad, and 1 when it crosses the second and fourth
u32 PickCutSides( const PolygonMesh& mesh, const Polygon& polygon, ModelOperations::CutAxis axis )
{
	const std::vector<Vec3> p        = GetPolygonPoints( mesh, polygon );
	const Vec3              along[2] = { p[1] - p[0] + p[2] - p[3], p[2] - p[1] + p[3] - p[0] };
	int                     index    = static_cast<int>( axis ) - 1;
	if( axis == ModelOperations::CutAxis::Auto )
	{
		const float lengthsSq[2] = { along[0].LengthSq(), along[1].LengthSq() };
		if( fabsf( lengthsSq[0] - lengthsSq[1] ) > Max( lengthsSq[0], lengthsSq[1] ) * 0.02f )
			return lengthsSq[1] > lengthsSq[0] ? 1 : 0;

		index = 1;
	}

	auto alignment = [index]( const Vec3& direction ) { return fabsf( direction[index] ) / Max( direction.Length(), eps_6 ); };
	return alignment( along[1] ) > alignment( along[0] ) ? 1 : 0;
}

// Note: A new point along a side with its UVs, counted from a
struct CutPoint
{
	u32 a    = 0;
	u32 b    = 0;
	u32 step = 0;

	bool operator<( const CutPoint& rhs ) const
	{
		if( a != rhs.a )
			return a < rhs.a;
		if( b != rhs.b )
			return b < rhs.b;

		return step < rhs.step;
	}
};
} // namespace

bool ModelOperations::SubdivideFaces( PolygonMesh& mesh, const std::vector<u32>& polygonIndices, u32 cuts, CutAxis axis, float smoothingAngle, std::vector<u32>& outPolygons )
{
	outPolygons.clear();
	std::vector<bool> bSelected( mesh.polygons.size(), false );
	for( const u32 polygonIndex : polygonIndices )
	{
		if( polygonIndex < mesh.polygons.size() )
		{
			bSelected[polygonIndex] = true;
		}
	}

	using Side  = std::pair<u32, u32>;
	auto sideOf = [&mesh]( u32 polygonIndex, u32 side ) {
		const Polygon& polygon = mesh.polygons[polygonIndex];
		const u32      a       = mesh.vertices[polygon.firstVertex + side % polygon.vertexCount].position;
		const u32      b       = mesh.vertices[polygon.firstVertex + ( side + 1 ) % polygon.vertexCount].position;
		return Side( Min( a, b ), Max( a, b ) );
	};
	auto isCutQuad = [&]( u32 polygonIndex ) { return bSelected[polygonIndex] && mesh.polygons[polygonIndex].vertexCount == 4; };

	std::map<Side, std::vector<u32>> quadsBySide;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		for( u32 side = 0; isCutQuad( polygonIndex ) && side < 4; ++side )
		{
			quadsBySide[sideOf( polygonIndex, side )].push_back( polygonIndex );
		}
	}

	// Note: The sides that the cut of each face crosses, or -1 when it isn't cut. With Auto, the cut goes on to the quad across each of those
	// sides, so it goes around like a loop
	std::vector<int> cutSides( mesh.polygons.size(), -1 );
	for( u32 seed = 0; cuts > 0 && seed < mesh.polygons.size(); ++seed )
	{
		if( !isCutQuad( seed ) || cutSides[seed] >= 0 )
			continue;

		cutSides[seed]         = static_cast<int>( PickCutSides( mesh, mesh.polygons[seed], axis ) );
		std::vector<u32> queue = { seed };
		while( axis == CutAxis::Auto && !queue.empty() )
		{
			const u32 current = queue.back();
			queue.pop_back();
			for( u32 side = static_cast<u32>( cutSides[current] ); side < 4; side += 2 )
			{
				const Side shared = sideOf( current, side );
				for( const u32 next : quadsBySide[shared] )
				{
					for( u32 nextSide = 0; cutSides[next] < 0 && nextSide < 4; ++nextSide )
					{
						if( sideOf( next, nextSide ) == shared )
						{
							cutSides[next] = static_cast<int>( nextSide % 2 );
							queue.push_back( next );
						}
					}
				}
			}
		}
	}

	// Note: The new positions of each side that is cut, from the end with the lower index to the other one
	std::map<Side, std::vector<u32>> cutPoints;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		for( u32 side = static_cast<u32>( cutSides[polygonIndex] ); cutSides[polygonIndex] >= 0 && side < 4; side += 2 )
		{
			const Side ends           = sideOf( polygonIndex, side );
			const auto [points, bNew] = cutPoints.try_emplace( ends );
			for( u32 k = 1; bNew && k <= cuts; ++k )
			{
				const float t = static_cast<float>( k ) / static_cast<float>( cuts + 1 );
				points->second.push_back( static_cast<u32>( mesh.positions.size() ) );
				mesh.positions.push_back( mesh.positions[ends.first] + ( mesh.positions[ends.second] - mesh.positions[ends.first] ) * Scalar( t ) );
				if( !mesh.weights.empty() )
				{
					mesh.weights.push_back( BlendWeights( mesh.weights[ends.first], mesh.weights[ends.second], t ) );
				}
			}
		}
	}
	if( cutPoints.empty() )
		return false;

	// Note: The vertex at step k of cuts + 1 from a to b. Faces that share the UVs of a and b also share the new one
	std::map<CutPoint, u32> uvPoints;
	auto                    pointOn = [&]( const PolygonVertex& a, const PolygonVertex& b, u32 k ) {
		if( k == 0 || k == cuts + 1 )
			return k == 0 ? a : b;

		const std::vector<u32>& points = cutPoints.at( Side( Min( a.position, b.position ), Max( a.position, b.position ) ) );
		PolygonVertex           vertex;
		vertex.position = points[a.position < b.position ? k - 1 : cuts - k];
		if( a.uv != PolygonVertex::kNoIndex && b.uv != PolygonVertex::kNoIndex )
		{
			const auto key        = a.uv <= b.uv ? CutPoint{ a.uv, b.uv, k } : CutPoint{ b.uv, a.uv, cuts + 1 - k };
			const auto [it, bNew] = uvPoints.try_emplace( key, static_cast<u32>( mesh.uvs.size() ) );
			if( bNew )
			{
				const float t  = static_cast<float>( k ) / static_cast<float>( cuts + 1 );
				const Vec2  uv = mesh.uvs[a.uv] + ( mesh.uvs[b.uv] - mesh.uvs[a.uv] ) * Scalar( t );
				mesh.uvs.push_back( uv );
			}
			vertex.uv = it->second;
		}
		return vertex;
	};

	// Note: Every face that has a side that was cut gets the new vertices on it
	std::vector<PolygonVertex> vertices;
	std::vector<Polygon>       polygons;
	std::vector<u32>           touched;
	auto                       emit = [&]( const std::vector<PolygonVertex>& corners, const std::string& materialSlot ) {
		Polygon polygon;
		polygon.firstVertex  = static_cast<u32>( vertices.size() );
		polygon.materialSlot = materialSlot;
		bool bCut            = false;
		for( u64 i = 0; i < corners.size(); ++i )
		{
			const PolygonVertex& a = corners[i];
			const PolygonVertex& b = corners[( i + 1 ) % corners.size()];
			vertices.push_back( a );
			const bool bCutSide = cutPoints.contains( Side( Min( a.position, b.position ), Max( a.position, b.position ) ) );
			for( u32 k = 1; bCutSide && k <= cuts; ++k )
			{
				vertices.push_back( pointOn( a, b, k ) );
			}
			bCut |= bCutSide;
		}
		polygon.vertexCount = static_cast<u32>( vertices.size() ) - polygon.firstVertex;
		polygons.push_back( polygon );
		return bCut;
	};

	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon              polygon = mesh.polygons[polygonIndex];
		std::vector<PolygonVertex> corners( mesh.vertices.begin() + polygon.firstVertex, mesh.vertices.begin() + polygon.firstVertex + polygon.vertexCount );
		const u32                  first = static_cast<u32>( polygons.size() );
		if( cutSides[polygonIndex] < 0 )
		{
			if( emit( corners, polygon.materialSlot ) )
			{
				touched.push_back( first );
			}
		}
		else
		{
			// Note: Makes the bands in order from the start of the first side that is cut, counterclockwise like the quad
			PolygonVertex quad[4];
			for( u32 i = 0; i < 4; ++i )
			{
				quad[i] = corners[( static_cast<u32>( cutSides[polygonIndex] ) + i ) % 4];
			}
			for( u32 band = 0; band <= cuts; ++band )
			{
				touched.push_back( static_cast<u32>( polygons.size() ) );
				emit( { pointOn( quad[0], quad[1], band ), pointOn( quad[0], quad[1], band + 1 ), pointOn( quad[2], quad[3], cuts - band ), pointOn( quad[2], quad[3], cuts + 1 - band ) }, polygon.materialSlot );
			}
		}
		for( u32 added = first; bSelected[polygonIndex] && added < polygons.size(); ++added )
		{
			outPolygons.push_back( added );
		}
	}

	mesh.vertices = std::move( vertices );
	mesh.polygons = std::move( polygons );
	AutoSmooth( mesh, smoothingAngle, touched );
	return true;
}

u64 ModelOperations::RemoveDoubledFaces( PolygonMesh& mesh )
{
	std::map<std::vector<u32>, std::vector<u32>> facesOn;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon&   polygon = mesh.polygons[polygonIndex];
		std::vector<u32> positions;
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			positions.push_back( mesh.vertices[polygon.firstVertex + i].position );
		}
		std::sort( positions.begin(), positions.end() );
		facesOn[positions].push_back( polygonIndex );
	}

	std::vector<u32> doubled;
	for( const auto& [positions, faces] : facesOn )
	{
		if( faces.size() >= 2 )
		{
			doubled.insert( doubled.end(), faces.begin(), faces.end() );
		}
	}
	return DeleteFaces( mesh, doubled ) ? doubled.size() : 0;
}

namespace
{
float GetHeight( const PrimitiveParameters& parameters )
{
	if( parameters.shape == PrimitiveShape::Cube )
		return parameters.size.y;
	if( parameters.shape == PrimitiveShape::Cylinder || parameters.shape == PrimitiveShape::Capsule )
		return parameters.depth;

	return parameters.radius * 2.0f;
}
} // namespace

Matrix44 ModelOperations::PlaceOnFace( const std::vector<Vec3>& corners, PrimitiveParameters& inOutParameters )
{
	const Vec3 center = GetCentroid( corners );
	const Vec3 normal = corners.size() >= 3 ? ::GetPolygonNormal( corners ) : Vec3::V_Zero;
	if( normal.IsZero() )
		return MakeTranslation( center );

	/*
	   The shortest turn taking up (Y) to the normal n, by Rodrigues' formula with v = Y x n and c = Y . n:
	       R a = a c + v x a + v ( v . a ) / ( 1 + c )
	   Its columns are where X, Y and Z go. Facing straight down it is half a turn around X
	*/
	const Vec3  basis[3] = { Vec3::V_Right, Vec3::V_Up, Vec3::V_Back };
	const float cosine   = Dot( basis[1], normal );
	const Vec3  turn     = Cross( basis[1], normal );
	Vec3        axes[3];
	for( int i = 0; i < 3; ++i )
	{
		if( cosine < -1.0f + 1e-6f )
		{
			axes[i] = basis[i] * Scalar( i == 0 ? 1.0f : -1.0f );
		}
		else
		{
			axes[i] = basis[i] * Scalar( cosine ) + Cross( turn, basis[i] ) + turn * Scalar( Dot( turn, basis[i] ) / ( 1.0f + cosine ) );
		}
	}

	// Note: The lengths are equal within a thousandth of the longest
	auto isEven = []( const std::vector<float>& lengths ) {
		float shortest = lengths[0];
		float longest  = lengths[0];
		for( const float length : lengths )
		{
			shortest = Min( shortest, length );
			longest  = Max( longest, length );
		}
		return longest > 0.0f && longest - shortest <= longest * 1e-3f;
	};
	const u64          count = corners.size();
	std::vector<float> sides;
	std::vector<float> spokes;
	for( u64 i = 0; i < count; ++i )
	{
		sides.push_back( ( corners[( i + 1 ) % count] - corners[i] ).Length() );
		spokes.push_back( center.Distance( corners[i] ) );
	}

	// Note: In a rectangle, all the corners are at the same distance from the center, and opposite sides have the same length
	PrimitiveParameters& p = inOutParameters;
	if( p.shape == PrimitiveShape::Cube && count == 4 && isEven( spokes ) && isEven( { sides[0], sides[2] } ) && isEven( { sides[1], sides[3] } ) )
	{
		axes[0] = NormalizeSafe( corners[1] - corners[0] );
		axes[1] = normal;
		axes[2] = Cross( axes[0], normal );
		p.size  = Vec3( sides[0], p.size.y, sides[1] );
	}
	else if( p.shape != PrimitiveShape::Cube && count >= 5 && isEven( spokes ) && isEven( sides ) )
	{
		// Note: The first vertex of a cylinder or sphere is on +Z, so it goes to the first corner. An even number of rings gives the sphere an
		// equator, which matches the outline of the face like the end of a capsule
		axes[2]    = NormalizeSafe( corners[0] - center );
		axes[1]    = normal;
		axes[0]    = Cross( normal, axes[2] );
		p.radius   = spokes[0];
		p.segments = static_cast<u32>( count );
		p.rings += p.shape == PrimitiveShape::UVSphere ? p.rings % 2 : 0;
		if( p.shape == PrimitiveShape::Capsule )
		{
			// Note: Long enough for its two round ends
			p.depth = Max( p.depth, p.radius * 4.0f );
		}
	}

	const bool  bOnEquator = p.shape == PrimitiveShape::UVSphere && p.segments == count && isEven( spokes ) && count >= 5;
	const float height     = bOnEquator ? 0.0f : GetHeight( p );
	Matrix44    placement  = MakeTranslation( center + normal * Scalar( height * 0.5f ) );
	for( int i = 0; i < 3; ++i )
	{
		placement.col[i] = Vec4( axes[i], 0.0f );
	}
	return placement;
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

bool ModelOperations::HasJoints( const ModelSource& source )
{
	for( const ModelSource::BoneDetails& details : source.bones )
	{
		if( details.bJoint )
			return true;
	}
	return false;
}

u64 ModelOperations::GetEdgeCount( const ModelSource& source )
{
	u64 count = 0;
	for( const ModelSource::Mesh& mesh : source.meshes )
	{
		count += GetEdges( mesh.geometry ).size();
	}
	return count;
}

void ModelOperations::Transform( ModelSource& source, const Matrix44& transform )
{
	// Note: Takes the geometry to the model's space, transforms it, and takes it back to the space of the bone
	for( u32 meshIndex = 0; meshIndex < source.meshes.size(); ++meshIndex )
	{
		// Note: A bone with a scale of 0 is left out, as its space has no inverse
		const Matrix44 model = source.GetMeshMatrix( meshIndex );
		if( !model.IsInvertible() )
			continue;

		source.meshes[meshIndex].geometry.Transform( Inverse( model ) * transform * model );
	}
}

void ModelOperations::FlipFaces( ModelSource& source )
{
	for( ModelSource::Mesh& mesh : source.meshes )
	{
		FlipFaces( mesh.geometry );
	}
}

void ModelOperations::AutoSmooth( ModelSource& source, float smoothingAngle )
{
	for( ModelSource::Mesh& mesh : source.meshes )
	{
		AutoSmooth( mesh.geometry, smoothingAngle );
	}
}

u64 ModelOperations::MergeByDistance( ModelSource& source, float distance, float smoothingAngle )
{
	u64 merged = 0;
	for( ModelSource::Mesh& mesh : source.meshes )
	{
		merged += MergeByDistance( mesh.geometry, distance, smoothingAngle );
	}
	return merged;
}

u64 ModelOperations::RemoveUnused( ModelSource& source )
{
	u64 removed = 0;
	for( ModelSource::Mesh& mesh : source.meshes )
	{
		removed += RemoveUnused( mesh.geometry );
	}
	return removed;
}

u64 ModelOperations::Triangulate( ModelSource& source )
{
	u64 added = 0;
	for( ModelSource::Mesh& mesh : source.meshes )
	{
		added += Triangulate( mesh.geometry );
	}
	return added;
}

u64 ModelOperations::MergeFlatFaces( ModelSource& source, float flatAngle, float smoothingAngle )
{
	u64 joined = 0;
	for( ModelSource::Mesh& mesh : source.meshes )
	{
		joined += MergeFlatFaces( mesh.geometry, flatAngle, smoothingAngle );
	}
	return joined;
}

bool ModelOperations::RenameBone( ModelSource& source, u32 bone, std::string_view name )
{
	if( bone >= source.GetBoneCount() || source.skeleton.bones[bone].name == name )
		return false;

	source.skeleton.bones[bone].name = std::string( name );
	for( ModelSource::Mesh& mesh : source.meshes )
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
// Note: Allows for rounding, compared to the size of the values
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

// Note: A new key copies the interpolation of the key before it. Returns false when there was already a key with that value
bool SetCurveKey( AnimationClip::Curve& curve, i64 time, float value )
{
	auto keyIt = std::lower_bound( curve.keys.begin(), curve.keys.end(), time, []( const AnimationClip::Key& key, i64 value ) { return key.time < value; } );
	if( keyIt != curve.keys.end() && keyIt->time == time )
	{
		const bool bChanged = keyIt->value != value;
		keyIt->value        = value;
		return bChanged;
	}

	AnimationClip::Key key{ time, value, AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto };
	if( !curve.keys.empty() )
	{
		const AnimationClip::Key& neighbor = keyIt != curve.keys.begin() ? *( keyIt - 1 ) : *keyIt;
		key.flags                          = neighbor.flags;
		key.data                           = neighbor.data;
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
			if( bone != ModelSource::kNoIndex && channel.bone != bone )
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

// Note: Where the bone was bound, or where it is when it isn't bound. Without bInModel it leaves out the root matrix, like bind matrices do
Matrix44 GetBindOrModelMatrix( const ModelSource& source, u32 bone, bool bInModel = true )
{
	const bool     bBound = bone < source.bones.size() && source.bones[bone].bBound;
	const Matrix44 model  = bBound ? source.skeleton.rootMatrix * source.bones[bone].bindMatrix : source.GetBoneMatrix( bone );
	return bInModel ? model : Inverse( source.skeleton.rootMatrix ) * model;
}

// Note: Where the mesh was bound, from a bone of its skin, or where it is when it has no skin. Without the root matrix
Matrix44 GetMeshBindPlace( const ModelSource& source, const ModelSource::Mesh& mesh )
{
	const std::vector<ModelSource::SkinBone>& bound = mesh.skin.bones;
	return !bound.empty() ? bound[0].boneBindMatrix * bound[0].meshBindMatrix : GetBindOrModelMatrix( source, mesh.bone, false );
}

u32 FindSkinBone( const ModelSource::Mesh& mesh, u32 bone )
{
	for( u32 i = 0; i < mesh.skin.bones.size(); ++i )
	{
		if( mesh.skin.bones[i].bone == bone )
			return i;
	}
	return ModelSource::kNoIndex;
}

// Note: Binds the bone where it is now. Returns kNoIndex for a bone with a scale of 0, as its space has no inverse
u32 AddSkinBone( const ModelSource& source, ModelSource::Mesh& mesh, u32 bone )
{
	const Matrix44 boneBind = GetBindOrModelMatrix( source, bone, false );
	if( !boneBind.IsInvertible() )
		return ModelSource::kNoIndex;

	ModelSource::SkinBone added;
	added.bone           = bone;
	added.boneBindMatrix = boneBind;
	added.meshBindMatrix = Inverse( boneBind ) * GetMeshBindPlace( source, mesh );
	mesh.skin.bones.push_back( added );
	return static_cast<u32>( mesh.skin.bones.size() - 1 );
}

// Note: Also true when bone is the ancestor itself
bool IsUnder( const ModelSource& source, u32 bone, u32 ancestor )
{
	const u64 count = source.GetBoneCount();
	for( u64 steps = 0; bone < count && steps <= count; ++steps )
	{
		if( bone == ancestor )
			return true;
		bone = source.skeleton.bones[bone].parent;
	}
	return false;
}

// Note: Changes the side like Blender: Arm.L to Arm.R, L_Arm to R_Arm, LeftArm to RightArm. Empty for a name without a side
std::string GetMirroredName( const std::string& name )
{
	constexpr std::pair<const char*, const char*> kEnds[]     = { { ".L", ".R" }, { "_L", "_R" }, { ".l", ".r" }, { "_l", "_r" } };
	constexpr std::pair<const char*, const char*> kStarts[]   = { { "L_", "R_" }, { "l_", "r_" } };
	constexpr std::pair<const char*, const char*> kAnywhere[] = { { "Left", "Right" }, { "left", "right" }, { "LEFT", "RIGHT" } };
	for( const auto& [left, right] : kEnds )
	{
		for( const auto& [from, to] : { std::pair( left, right ), std::pair( right, left ) } )
		{
			if( name.ends_with( from ) )
				return name.substr( 0, name.size() - std::strlen( from ) ) + to;
		}
	}
	for( const auto& [left, right] : kStarts )
	{
		for( const auto& [from, to] : { std::pair( left, right ), std::pair( right, left ) } )
		{
			if( name.starts_with( from ) )
				return to + name.substr( std::strlen( from ) );
		}
	}
	for( const auto& [left, right] : kAnywhere )
	{
		for( const auto& [from, to] : { std::pair( left, right ), std::pair( right, left ) } )
		{
			const u64 at = name.find( from );
			if( at != std::string::npos )
				return name.substr( 0, at ) + to + name.substr( at + std::strlen( from ) );
		}
	}
	return {};
}

void RemapBoneReferences( ModelSource& source, const std::vector<u32>& newIndex )
{
	auto remap = [&newIndex]( u32 bone ) { return bone < newIndex.size() ? newIndex[bone] : ModelSource::kNoIndex; };
	for( ModelSource::Mesh& mesh : source.meshes )
	{
		mesh.bone = remap( mesh.bone );

		std::vector<u32>                   newSkinBone( mesh.skin.bones.size(), ModelSource::kNoIndex );
		std::vector<ModelSource::SkinBone> bones;
		for( u64 i = 0; i < mesh.skin.bones.size(); ++i )
		{
			ModelSource::SkinBone bone = mesh.skin.bones[i];
			bone.bone                  = remap( bone.bone );
			if( bone.bone != ModelSource::kNoIndex )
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
				std::erase_if( weights, [&newSkinBone]( const VertexWeight& weight ) { return weight.bone >= newSkinBone.size() || newSkinBone[weight.bone] == ModelSource::kNoIndex; } );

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

	for( AnimationClip& clip : source.animationLib.clips )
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

u32 ModelOperations::JoinMeshes( ModelSource& source, u32 target, const std::vector<u32>& others )
{
	if( target >= source.meshes.size() )
		return ModelSource::kNoIndex;

	const Matrix44 targetMatrix = source.GetMeshMatrix( target );
	if( !targetMatrix.IsInvertible() )
		return ModelSource::kNoIndex;

	std::vector<bool> bJoined( source.meshes.size(), false );
	for( const u32 other : others )
	{
		if( other >= source.meshes.size() || other == target || bJoined[other] )
			continue;

		PolygonMesh moved = source.meshes[other].geometry;
		Transform( moved, Inverse( targetMatrix ) * source.GetMeshMatrix( other ) );

		// Note: The weights have indices into the skin of the other mesh, and get the ones of the same bones in the target's skin
		ModelSource::Mesh&                     into     = source.meshes[target];
		const ModelSource::Skin                skin     = source.meshes[other].skin;
		PolygonMesh&                           geometry = into.geometry;
		std::vector<std::vector<VertexWeight>> weights  = moved.weights;
		for( std::vector<VertexWeight>& positionWeights : weights )
		{
			for( VertexWeight& weight : positionWeights )
			{
				const u32 bone     = weight.bone < skin.bones.size() ? skin.bones[weight.bone].bone : ModelSource::kNoIndex;
				u32       skinBone = FindSkinBone( into, bone );
				if( skinBone == ModelSource::kNoIndex && bone < source.GetBoneCount() )
				{
					skinBone = AddSkinBone( source, into, bone );
				}
				weight.bone = skinBone;
			}
			std::erase_if( positionWeights, []( const VertexWeight& weight ) { return weight.bone == ModelSource::kNoIndex; } );
		}
		if( !weights.empty() || !geometry.weights.empty() )
		{
			geometry.weights.resize( geometry.positions.size() );
			weights.resize( moved.positions.size() );
			geometry.weights.insert( geometry.weights.end(), weights.begin(), weights.end() );
		}

		const u32 positionOffset = static_cast<u32>( geometry.positions.size() );
		const u32 uvOffset       = static_cast<u32>( geometry.uvs.size() );
		const u32 normalOffset   = static_cast<u32>( geometry.normals.size() );
		const u32 vertexOffset   = static_cast<u32>( geometry.vertices.size() );
		geometry.positions.insert( geometry.positions.end(), moved.positions.begin(), moved.positions.end() );
		geometry.uvs.insert( geometry.uvs.end(), moved.uvs.begin(), moved.uvs.end() );
		geometry.normals.insert( geometry.normals.end(), moved.normals.begin(), moved.normals.end() );
		for( PolygonVertex vertex : moved.vertices )
		{
			vertex.position += positionOffset;
			vertex.uv     = vertex.uv != PolygonVertex::kNoIndex ? vertex.uv + uvOffset : vertex.uv;
			vertex.normal = vertex.normal != PolygonVertex::kNoIndex ? vertex.normal + normalOffset : vertex.normal;
			geometry.vertices.push_back( vertex );
		}
		for( Polygon polygon : moved.polygons )
		{
			polygon.firstVertex += vertexOffset;
			geometry.polygons.push_back( polygon );
		}
		bJoined[other] = true;
	}
	if( std::none_of( bJoined.begin(), bJoined.end(), []( bool bValue ) { return bValue; } ) )
		return ModelSource::kNoIndex;

	// Note: Goes from the last mesh, so the other indices don't change. The bone of a mesh stays when it is a joint, as it can move other things
	u32 targetBone = source.meshes[target].bone;
	for( u32 other = static_cast<u32>( bJoined.size() ); other-- > 0; )
	{
		if( !bJoined[other] )
			continue;

		const u32 bone = source.meshes[other].bone;
		source.meshes.erase( source.meshes.begin() + other );
		const bool bCarriesMore = std::any_of( source.meshes.begin(), source.meshes.end(), [bone]( const ModelSource::Mesh& mesh ) { return mesh.bone == bone; } );
		if( bone < source.GetBoneCount() && !source.bones[bone].bJoint && !bCarriesMore && DeleteBone( source, bone ) )
		{
			targetBone -= bone < targetBone ? 1 : 0;
		}
	}
	for( u32 meshIndex = 0; meshIndex < source.meshes.size(); ++meshIndex )
	{
		if( source.meshes[meshIndex].bone == targetBone )
			return meshIndex;
	}
	return ModelSource::kNoIndex;
}

bool ModelOperations::SetMeshPivot( ModelSource& source, u32 meshIndex, const Matrix44& modelMatrix )
{
	if( meshIndex >= source.meshes.size() || !source.meshes[meshIndex].skin.IsEmpty() || !modelMatrix.IsInvertible() )
		return false;

	const u32      bone = source.meshes[meshIndex].bone;
	const Matrix44 old  = source.GetMeshMatrix( meshIndex );
	if( source.bones[bone].bBound || !old.IsInvertible() )
		return false;

	// Note: Saves where the children are to put them back, as they move with the bone
	std::vector<std::pair<u32, Matrix44>> children;
	for( u32 child = 0; child < source.GetBoneCount(); ++child )
	{
		if( source.skeleton.bones[child].parent == bone )
		{
			children.emplace_back( child, source.GetBoneMatrix( child ) );
		}
	}
	if( !SetBoneModelMatrix( source, bone, modelMatrix ) )
		return false;

	source.meshes[meshIndex].geometry.Transform( Inverse( source.GetMeshMatrix( meshIndex ) ) * old );
	for( const auto& [child, matrix] : children )
	{
		SetBoneModelMatrix( source, child, matrix );
	}
	return true;
}

Matrix44 ModelOperations::GetGeometryPivot( const ModelSource& source, u32 meshIndex, bool bBottom )
{
	if( meshIndex >= source.meshes.size() || source.meshes[meshIndex].geometry.positions.empty() )
		return source.GetMeshMatrix( meshIndex );

	BoundingBox bounds;
	for( const Vec3& position : source.meshes[meshIndex].geometry.positions )
	{
		bounds.Add( position );
	}
	Vec3 middle = bounds.GetCenter();
	if( bBottom )
	{
		middle.y = bounds.min.y;
	}
	const Matrix44 matrix = source.GetMeshMatrix( meshIndex );
	return MakeTranslation( TransformPoint( matrix, middle ) - Vec3( matrix.col[3] ) ) * matrix;
}

bool ModelOperations::DeleteBone( ModelSource& source, u32 bone )
{
	if( bone >= source.GetBoneCount() )
		return false;

	std::vector<u32> newIndex( source.GetBoneCount() );
	for( u32 i = 0; i < newIndex.size(); ++i )
	{
		newIndex[i] = i < bone ? i : i - 1;
	}
	newIndex[bone] = ModelSource::kNoIndex;

	// Note: Adds the parent's transform to each child, so they stay where they are
	std::vector<BoneData>& bones   = source.skeleton.bones;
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
	source.bones.erase( source.bones.begin() + bone );
	for( BoneData& other : bones )
	{
		other.parent = other.parent < newIndex.size() ? newIndex[other.parent] : BoneData::kNoParent;
	}

	std::erase_if( source.meshes, [bone]( const ModelSource::Mesh& mesh ) { return mesh.bone == bone; } );
	RemapBoneReferences( source, newIndex );
	return true;
}

bool ModelOperations::SetBoneModelMatrix( ModelSource& source, u32 bone, const Matrix44& modelMatrix )
{
	const u64 count = source.GetBoneCount();
	if( bone >= count || !source.skeleton.rootMatrix.IsInvertible() )
		return false;

	// Note: Works without the root matrix, like the bind matrices
	BoneData&                 data         = source.skeleton.bones[bone];
	ModelSource::BoneDetails& details      = source.bones[bone];
	const Matrix44            fromModel    = Inverse( source.skeleton.rootMatrix );
	const Matrix44            matrix       = fromModel * modelMatrix;
	const Matrix44            parentMatrix = data.parent < count ? fromModel * source.GetBoneMatrix( data.parent ) : Matrix44();
	const Matrix44            rest         = fromModel * source.GetBoneMatrix( bone );

	// Note: A scale of 0 has no inverse, so it isn't accepted in the bone, in its parent or in its bind matrix
	if( !matrix.IsInvertible() || !parentMatrix.IsInvertible() || ( details.bBound && !details.bindMatrix.IsInvertible() ) )
		return false;

	if( !details.bBound || IsCloseMatrix( rest, details.bindMatrix ) )
	{
		data.defaultTransform = GetScaledTransformFromMatrix44( Inverse( parentMatrix ) * matrix );
	}
	if( !details.bBound )
		return true;

	// Note: The bind matrices of the bone and of all the bones under it move together
	const Matrix44    move = matrix * Inverse( details.bindMatrix );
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
			ancestor = source.skeleton.bones[ancestor].parent;
		}
	}

	for( u64 i = 0; i < count; ++i )
	{
		if( bMoves[i] && source.bones[i].bBound )
		{
			source.bones[i].bindMatrix = move * source.bones[i].bindMatrix;
		}
	}

	// Note: The mesh is still bound at the same place, but its matrix is in the space of the bone, which moved
	for( ModelSource::Mesh& mesh : source.meshes )
	{
		for( ModelSource::SkinBone& skinBone : mesh.skin.bones )
		{
			// Note: A bind matrix with a scale of 0 has no inverse, so it isn't changed
			if( skinBone.bone < count && bMoves[skinBone.bone] && skinBone.boneBindMatrix.IsInvertible() )
			{
				const Matrix44 meshPlace = skinBone.boneBindMatrix * skinBone.meshBindMatrix;
				skinBone.boneBindMatrix  = move * skinBone.boneBindMatrix;
				skinBone.meshBindMatrix  = Inverse( skinBone.boneBindMatrix ) * meshPlace;
			}
		}
	}
	return true;
}

u32 ModelOperations::AddBone( ModelSource& source, u32 parent, const Matrix44& modelMatrix )
{
	const u64 count = source.GetBoneCount();
	if( parent != ModelSource::kNoIndex && parent >= count )
		return ModelSource::kNoIndex;

	const std::string name = GetUniqueBoneName( source, "Bone" );

	const Matrix44 parentShown = parent < count ? GetBindOrModelMatrix( source, parent ) : source.skeleton.rootMatrix;
	const bool     bBound      = parent < count ? source.bones[parent].bBound : std::any_of( source.bones.begin(), source.bones.end(), []( const ModelSource::BoneDetails& details ) { return details.bBound; } );
	if( !parentShown.IsInvertible() || ( bBound && !source.skeleton.rootMatrix.IsInvertible() ) )
		return ModelSource::kNoIndex;

	const u32 bone = source.AddBone( name, parent, GetScaledTransformFromMatrix44( Inverse( parentShown ) * modelMatrix ), true );
	if( bBound )
	{
		source.bones[bone].bBound     = true;
		source.bones[bone].bindMatrix = Inverse( source.skeleton.rootMatrix ) * modelMatrix;
	}
	return bone;
}

u32 ModelOperations::AddMesh( ModelSource& source, std::string_view name, PolygonMesh geometry, const Matrix44& placement )
{
	if( !source.skeleton.rootMatrix.IsInvertible() )
		return ModelSource::kNoIndex;

	const u32 meshIndex = source.AddMesh( GetUniqueBoneName( source, name ), std::move( geometry ) );
	const u32 bone      = source.meshes[meshIndex].bone;

	// Note: The root matrix converts the units and axes of the file to the engine's, and this undoes it
	source.skeleton.bones[bone].defaultTransform = GetScaledTransformFromMatrix44( Inverse( source.skeleton.rootMatrix ) * placement );
	return bone;
}

bool ModelOperations::SetBoneWeight( ModelSource& source, u32 meshIndex, const std::vector<u32>& positions, u32 bone, float weight )
{
	if( meshIndex >= source.meshes.size() || bone >= source.GetBoneCount() )
		return false;

	ModelSource::Mesh& mesh     = source.meshes[meshIndex];
	PolygonMesh&       geometry = mesh.geometry;
	weight                      = Clamp( weight, 0.0f, 1.0f );

	// Note: The bone is only added to the skin when it is going to have some weight
	u32 skinBone = FindSkinBone( mesh, bone );
	if( skinBone == ModelSource::kNoIndex )
	{
		if( weight <= 0.0f || positions.empty() )
			return false;

		skinBone = AddSkinBone( source, mesh, bone );
		if( skinBone == ModelSource::kNoIndex )
			return false;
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

bool ModelOperations::NormalizeWeights( ModelSource& source, u32 meshIndex, const std::vector<u32>& positions )
{
	if( meshIndex >= source.meshes.size() )
		return false;

	PolygonMesh& geometry = source.meshes[meshIndex].geometry;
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

bool ModelOperations::SetBoneParent( ModelSource& source, u32 bone, u32 parent )
{
	const u64 count = source.GetBoneCount();
	if( bone >= count || ( parent != ModelSource::kNoIndex && ( parent >= count || IsUnder( source, parent, bone ) ) ) || source.skeleton.bones[bone].parent == parent )
		return false;

	const Matrix44 parentMatrix = parent < count ? source.GetBoneMatrix( parent ) : source.skeleton.rootMatrix;
	if( !parentMatrix.IsInvertible() )
		return false;

	// Note: Bind matrices don't depend on the parent, so a bound bone is still bound at the same place
	// Todo: Its keys stay in the old parent's space, so a clip moves it from the new one
	BoneData& data        = source.skeleton.bones[bone];
	data.defaultTransform = GetScaledTransformFromMatrix44( Inverse( parentMatrix ) * source.GetBoneMatrix( bone ) );
	data.parent           = parent;
	return true;
}

bool ModelOperations::SetAutomaticWeights( ModelSource& source, u32 meshIndex, float blend )
{
	if( meshIndex >= source.meshes.size() )
		return false;

	// Note: Joints with a scale of 0 can't be bound, so they are left out like the ones that don't deform
	const u32         count = static_cast<u32>( source.GetBoneCount() );
	std::vector<bool> bDeforms( count, false );
	std::vector<Vec3> heads( count );
	for( u32 bone = 0; bone < count; ++bone )
	{
		const Matrix44 matrix = GetBindOrModelMatrix( source, bone, false );
		heads[bone]           = Vec3( matrix.col[3] );
		bDeforms[bone]        = source.bones[bone].bJoint && source.bones[bone].Editor_bDeform && matrix.IsInvertible();
	}

	// Note: Each joint has a line to each of its child joints, which is the part that it moves, like the head and tail of a bone in Blender. One
	// without children goes on in the direction of its parent for half of that length, like a hand after the wrist
	struct Segment
	{
		u32  joint = 0;
		u32  child = ModelSource::kNoIndex;
		Vec3 tail;
	};
	std::vector<Segment> segments;
	for( u32 bone = 0; bone < count; ++bone )
	{
		if( !bDeforms[bone] )
			continue;

		bool bChildren = false;
		for( u32 child = 0; child < count; ++child )
		{
			if( source.skeleton.bones[child].parent == bone && source.bones[child].bJoint )
			{
				segments.push_back( { bone, child, heads[child] } );
				bChildren = true;
			}
		}
		const u32 parent = source.skeleton.bones[bone].parent;
		if( !bChildren )
		{
			const Vec3 along = parent < count && source.bones[parent].bJoint ? ( heads[bone] - heads[parent] ) * Scalar( 0.5f ) : Vec3::V_Zero;
			segments.push_back( { bone, ModelSource::kNoIndex, heads[bone] + along } );
		}
	}
	if( segments.empty() )
		return false;

	ModelSource::Mesh& mesh     = source.meshes[meshIndex];
	PolygonMesh&       geometry = mesh.geometry;
	const Matrix44     place    = GetMeshBindPlace( source, mesh );
	std::vector<u32>   skinBone( count, ModelSource::kNoIndex );
	auto               addWeight = [&]( u32 position, u32 joint, float weight ) {
		if( weight <= 0.0f )
			return;

		if( skinBone[joint] == ModelSource::kNoIndex )
		{
			skinBone[joint] = FindSkinBone( mesh, joint );
		}
		if( skinBone[joint] == ModelSource::kNoIndex )
		{
			skinBone[joint] = AddSkinBone( source, mesh, joint );
		}
		geometry.weights[position].push_back( VertexWeight{ skinBone[joint], weight } );
	};

	// Note: A simple version of Blender's Automatic Weights. A vertex follows its nearest bone. Near an end of the bone, within blend of its
	// length, it also follows the bone at the other side of that joint, up to half of the weight at the joint itself. So a limb only bends
	// around its joints, and a vertex has three bones at most
	blend = Clamp( blend, 0.0f, 0.5f );
	geometry.weights.assign( geometry.positions.size(), {} );
	for( u32 position = 0; position < geometry.positions.size(); ++position )
	{
		const Vec3     point   = TransformPoint( place, geometry.positions[position] );
		const Segment* nearest = nullptr;
		float          bestSq  = FLT_MAX;
		for( const Segment& segment : segments )
		{
			const float distanceSq = GetDistanceToSegmentSq( point, heads[segment.joint], segment.tail );
			if( distanceSq < bestSq )
			{
				bestSq  = distanceSq;
				nearest = &segment;
			}
		}

		const Vec3  axis     = nearest->tail - heads[nearest->joint];
		const float lengthSq = axis.LengthSq();
		const float t        = lengthSq > eps_12 ? Clamp( Dot( point - heads[nearest->joint], axis ) / lengthSq, 0.0f, 1.0f ) : 0.5f;
		const u32   parent   = source.skeleton.bones[nearest->joint].parent;
		const bool  bParent  = parent < count && bDeforms[parent];
		const bool  bChild   = nearest->child != ModelSource::kNoIndex && bDeforms[nearest->child];
		const float toParent = bParent && blend > 0.0f && t < blend ? 0.5f * ( 1.0f - t / blend ) : 0.0f;
		const float toChild  = bChild && blend > 0.0f && t > 1.0f - blend ? 0.5f * ( t - ( 1.0f - blend ) ) / blend : 0.0f;
		addWeight( position, nearest->joint, 1.0f - toParent - toChild );
		addWeight( position, parent, toParent );
		addWeight( position, nearest->child, toChild );
	}
	return true;
}
u64 ModelOperations::SymmetrizeBones( ModelSource& source, const std::vector<u32>& bones )
{
	// Note: Parents go first, so the mirrored parent already exists when a bone needs it
	const u64                        count = source.GetBoneCount();
	std::vector<std::pair<u64, u32>> order;
	for( const u32 bone : bones )
	{
		if( bone >= count || !source.bones[bone].bJoint || GetMirroredName( source.skeleton.bones[bone].name ).empty() )
			continue;

		u64 depth = 0;
		for( u32 parent = source.skeleton.bones[bone].parent; parent < count && depth <= count; parent = source.skeleton.bones[parent].parent )
		{
			++depth;
		}
		order.push_back( { depth, bone } );
	}
	std::sort( order.begin(), order.end() );

	// Note: Mirrors across X on both sides of the matrix, so it is still a rotation and not a mirror
	const Matrix44 mirror = MakeScale( Vec3( -1.0f, 1.0f, 1.0f ) );
	u64            done   = 0;
	for( const auto& [depth, bone] : order )
	{
		const std::string name     = GetMirroredName( source.skeleton.bones[bone].name );
		const Matrix44    mirrored = mirror * GetBindOrModelMatrix( source, bone ) * mirror;
		const u32         other    = source.FindBone( name );
		if( other != ModelSource::kNoIndex )
		{
			done += SetBoneModelMatrix( source, other, mirrored ) ? 1 : 0;
			continue;
		}

		// Note: Hangs from the mirrored parent. When the parent has no side, like a spine, both sides hang from it
		u32               parent       = source.skeleton.bones[bone].parent;
		const std::string parentMirror = parent < count ? GetMirroredName( source.skeleton.bones[parent].name ) : std::string();
		if( !parentMirror.empty() && source.FindBone( parentMirror ) != ModelSource::kNoIndex )
		{
			parent = source.FindBone( parentMirror );
		}
		const u32 added = AddBone( source, parent, mirrored );
		if( added != ModelSource::kNoIndex )
		{
			source.skeleton.bones[added].name = name;
			++done;
		}
	}
	return done;
}

std::string ModelOperations::GetUniqueClipName( const ModelSource& source, std::string_view name )
{
	return GetUniqueName( name, [&source]( std::string_view other ) { return source.animationLib.FindClip( other ) != nullptr; } );
}

u32 ModelOperations::AddClip( ModelSource& source )
{
	if( source.GetBoneCount() == 0 )
		return ModelSource::kNoIndex;

	// Note: Ends on a whole frame, as some frame rates don't have one at the second
	const double  frameRate = source.animationLib.frameRate;
	AnimationClip clip;
	clip.name = GetUniqueClipName( source, "Clip" );
	clip.stop = std::llround( std::round( frameRate ) * static_cast<double>( AnimationClip::kTicksPerSecond ) / frameRate );
	clip.layers.push_back( AnimationClip::Layer{ "BaseLayer" } );
	source.animationLib.clips.push_back( std::move( clip ) );
	return static_cast<u32>( source.animationLib.clips.size() - 1 );
}

u32 ModelOperations::DuplicateClip( ModelSource& source, u64 clipIndex )
{
	std::vector<AnimationClip>& clips = source.animationLib.clips;
	if( clipIndex >= clips.size() )
		return ModelSource::kNoIndex;

	AnimationClip copy = clips[clipIndex];
	copy.name          = GetUniqueClipName( source, copy.name );
	clips.push_back( std::move( copy ) );
	return static_cast<u32>( clips.size() - 1 );
}

bool ModelOperations::RenameClip( ModelSource& source, u64 clipIndex, std::string_view name )
{
	if( clipIndex >= source.animationLib.clips.size() || name.empty() || source.animationLib.FindClip( name ) != nullptr )
		return false;

	source.animationLib.clips[clipIndex].name = std::string( name );
	return true;
}

bool ModelOperations::DeleteClip( ModelSource& source, u64 clipIndex )
{
	std::vector<AnimationClip>& clips = source.animationLib.clips;
	if( clipIndex >= clips.size() )
		return false;

	clips.erase( clips.begin() + static_cast<i64>( clipIndex ) );
	return true;
}

namespace
{
void MatchCurveEnds( AnimationClip::Curve& curve, i64 start, i64 stop, bool bAngle )
{
	constexpr float kTurn = 360.0f;

	// Note: With one key the value never changes, so the ends are already the same
	if( curve.keys.size() < 2 )
		return;

	const u64           first   = CurveOperations::InsertKey( curve, start );
	const u64           last    = CurveOperations::InsertKey( curve, stop );
	const float         value   = curve.keys[first].value;
	const float         turns   = bAngle ? std::round( ( curve.keys[last].value - value ) / kTurn ) : 0.0f;
	AnimationClip::Key& lastKey = curve.keys[last];
	lastKey.value               = value + turns * kTurn;

	// Note: The automatic slope that the key would have if the clip went on after its end, from the keys at both sides of it
	const AnimationClip::Key& next     = curve.keys[first + 1];
	const AnimationClip::Key& previous = curve.keys[last - 1];
	const double              rise     = static_cast<double>( next.value - value ) + static_cast<double>( lastKey.value - previous.value );
	const double              seconds  = static_cast<double>( next.time - start + stop - previous.time ) / static_cast<double>( AnimationClip::kTicksPerSecond );
	const double              slope    = rise / seconds;

	// Note: Only a cubic key has slopes. The one that arrives at the last key belongs to the key before it
	const bool bCubicEnd = CurveOperations::GetInterpolation( curve, last - 1 ) == AnimationClip::Key::kCubic;
	if( CurveOperations::GetInterpolation( curve, first ) == AnimationClip::Key::kCubic )
	{
		CurveOperations::SetSlopes( curve, first, slope, slope );
	}
	if( bCubicEnd )
	{
		CurveOperations::SetSlopes( curve, last, slope, slope );
	}
}
} // namespace

bool ModelOperations::MatchClipEnds( ModelSource& source, u64 clipIndex )
{
	if( clipIndex >= source.animationLib.clips.size() )
		return false;

	AnimationClip& clip = source.animationLib.clips[clipIndex];
	if( clip.stop <= clip.start )
		return false;

	bool bChanged = false;
	for( AnimationClip::Layer& layer : clip.layers )
	{
		for( AnimationClip::Channel& channel : layer.channels )
		{
			for( std::optional<AnimationClip::Curve>& curve : channel.curves )
			{
				if( !curve.has_value() )
					continue;

				const std::vector<AnimationClip::Key> before = curve->keys;
				MatchCurveEnds( *curve, clip.start, clip.stop, channel.target == AnimationClip::Target::Rotation );
				bChanged |= curve->keys != before;
			}
		}
	}
	return bChanged;
}

namespace
{
AnimationClip::Mark* FindMark( ModelSource& source, u64 clipIndex, u64 markIndex )
{
	std::vector<AnimationClip>& clips = source.animationLib.clips;
	return clipIndex < clips.size() && markIndex < clips[clipIndex].marks.size() ? &clips[clipIndex].marks[markIndex] : nullptr;
}

void SortMarks( AnimationClip& clip )
{
	std::stable_sort( clip.marks.begin(), clip.marks.end(), []( const AnimationClip::Mark& a, const AnimationClip::Mark& b ) { return a.time < b.time; } );
}
} // namespace

bool ModelOperations::AddMark( ModelSource& source, u64 clipIndex, std::string_view name, i64 time )
{
	if( clipIndex >= source.animationLib.clips.size() || name.empty() )
		return false;

	AnimationClip& clip = source.animationLib.clips[clipIndex];
	clip.marks.push_back( { std::string( name ), time } );
	SortMarks( clip );
	return true;
}

bool ModelOperations::MoveMark( ModelSource& source, u64 clipIndex, u64 markIndex, i64 time )
{
	AnimationClip::Mark* mark = FindMark( source, clipIndex, markIndex );
	if( mark == nullptr || mark->time == time )
		return false;

	mark->time = time;
	SortMarks( source.animationLib.clips[clipIndex] );
	return true;
}

bool ModelOperations::RenameMark( ModelSource& source, u64 clipIndex, u64 markIndex, std::string_view name )
{
	AnimationClip::Mark* mark = FindMark( source, clipIndex, markIndex );
	if( mark == nullptr || name.empty() || mark->name == name )
		return false;

	mark->name = std::string( name );
	return true;
}

bool ModelOperations::DeleteMark( ModelSource& source, u64 clipIndex, u64 markIndex )
{
	if( FindMark( source, clipIndex, markIndex ) == nullptr )
		return false;

	std::vector<AnimationClip::Mark>& marks = source.animationLib.clips[clipIndex].marks;
	marks.erase( marks.begin() + static_cast<i64>( markIndex ) );
	return true;
}

namespace
{
// Note: A corner of a mesh that moves with a foot or something under it, in the space of the bone that moves it the most
struct FootCorner
{
	u32  bone = 0;
	Vec3 position;
};

std::vector<FootCorner> GetFootCorners( const ModelSource& source, u32 foot )
{
	const auto              isInFootFn = [&source, foot]( u32 bone ) { return bone >= foot && bone < source.skeleton.bones[foot].end; };
	std::vector<FootCorner> corners;
	for( const ModelSource::Mesh& mesh : source.meshes )
	{
		if( mesh.skin.IsEmpty() )
		{
			for( u64 i = 0; i < mesh.geometry.positions.size() && isInFootFn( mesh.bone ); ++i )
			{
				corners.push_back( { mesh.bone, mesh.geometry.positions[i] } );
			}
			continue;
		}

		for( u64 i = 0; i < mesh.geometry.weights.size(); ++i )
		{
			VertexWeight heaviest;
			for( const VertexWeight& weight : mesh.geometry.weights[i] )
			{
				heaviest = weight.weight > heaviest.weight ? weight : heaviest;
			}
			const ModelSource::SkinBone& bone = mesh.skin.bones[heaviest.bone];
			if( heaviest.weight > 0.0f && isInFootFn( bone.bone ) )
			{
				corners.push_back( { bone.bone, TransformPoint( bone.meshBindMatrix, mesh.geometry.positions[i] ) } );
			}
		}
	}
	return corners;
}

// Note: Where a foot is in one moment of the clip
struct FootSample
{
	Vec3              place;
	std::vector<Vec3> corners;
	u64               lowest = 0;

	float GetHeight() const { return corners[lowest].y; }
};

FootSample SampleFoot( const Skeleton& skeleton, u32 foot, const std::vector<FootCorner>& corners )
{
	FootSample sample;
	sample.place = TransformPoint( skeleton.GetObjectMatrix( foot ), Vec3::V_Zero );
	for( const FootCorner& corner : corners )
	{
		sample.corners.push_back( TransformPoint( skeleton.GetObjectMatrix( corner.bone ), corner.position ) );
		if( sample.corners.back().y < sample.GetHeight() )
		{
			sample.lowest = sample.corners.size() - 1;
		}
	}
	return sample;
}
} // namespace

bool ModelOperations::FindSteps( ModelSource& source, u64 clipIndex, u32 firstFoot, u32 secondFoot )
{
	constexpr double kSamplesPerSecond = 240.0;
	constexpr float  kGround           = 0.005f;
	constexpr float  kSlowest          = 0.05f;

	const u64 boneCount = source.GetBoneCount();
	if( clipIndex >= source.animationLib.clips.size() || firstFoot >= boneCount || secondFoot >= boneCount || firstFoot == secondFoot )
		return false;

	AnimationClip&                clip       = source.animationLib.clips[clipIndex];
	const std::vector<FootCorner> corners[2] = { GetFootCorners( source, firstFoot ), GetFootCorners( source, secondFoot ) };
	const int                     count      = static_cast<int>( std::ceil( clip.GetLength() * kSamplesPerSecond ) );
	if( corners[0].empty() || corners[1].empty() || count <= 0 )
		return false;

	const DofData           dofData( source.skeleton );
	Skeleton                skeleton;
	std::vector<FootSample> samples[2];
	float                   floor = FLT_MAX;
	skeleton.SetData( source.skeleton );
	for( int i = 0; i <= count; ++i )
	{
		AnimPose pose( dofData );
		SampleClip( clip, clip.GetLength() * i / count, pose );
		skeleton.SetPose( pose.GetSkeletonPose() );
		for( int foot = 0; foot < 2; ++foot )
		{
			samples[foot].push_back( SampleFoot( skeleton, foot == 0 ? firstFoot : secondFoot, corners[foot] ) );
			floor = Min( floor, samples[foot].back().GetHeight() );
		}
	}

	// Note: How the corner on the ground moves. The bone of the foot isn't enough, as it also turns over the toes
	const float       sampleSeconds = static_cast<float>( clip.GetLength() / count );
	std::vector<Vec3> velocities;
	Vec3              sum = Vec3::V_Zero;
	for( int i = 0; i < count; ++i )
	{
		const int         foot = samples[0][i].GetHeight() < samples[1][i].GetHeight() ? 0 : 1;
		const FootSample& now  = samples[foot][i];
		if( now.GetHeight() < floor + kGround )
		{
			Vec3 moved = samples[foot][i + 1].corners[now.lowest] - now.corners[now.lowest];
			moved.y    = 0.0f;
			velocities.push_back( moved / Scalar( sampleSeconds ) );
			sum = sum + moved;
		}
	}
	const Vec3         back = NormalizeSafe( sum, Vec3::V_Zero );
	std::vector<float> speeds;
	for( const Vec3& velocity : velocities )
	{
		speeds.push_back( Dot( velocity, back ) );
	}
	if( speeds.empty() )
		return false;

	// Note: The one in the middle, as the foot goes at another speed when it lands and when it leaves
	std::sort( speeds.begin(), speeds.end() );
	const float speed = speeds[speeds.size() / 2];
	if( speed < kSlowest )
		return false;

	std::vector<AnimationClip::Mark> marks;
	for( int i = 0; i < count; ++i )
	{
		const float now  = Dot( samples[0][i].place - samples[1][i].place, back );
		const float next = Dot( samples[0][i + 1].place - samples[1][i + 1].place, back );
		if( ( now < 0.0f ) != ( next < 0.0f ) )
		{
			const double sample = i + static_cast<double>( now / ( now - next ) );
			marks.push_back( { kFeetTogetherMark, clip.GetTime( clip.GetLength() * sample / count ) } );
		}
	}
	if( marks.empty() )
		return false;

	// Note: Whole centimeters each second, as it isn't more precise than that
	clip.groundSpeed = std::round( speed * 100.0f ) / 100.0f;
	std::erase_if( clip.marks, []( const AnimationClip::Mark& mark ) { return mark.name == kFeetTogetherMark; } );
	clip.marks.insert( clip.marks.end(), marks.begin(), marks.end() );
	SortMarks( clip );
	return true;
}

bool ModelOperations::KeyBoneTransform( ModelSource& source, u64 clipIndex, u32 bone, i64 time, const ScaledTransform& local, bool bKeyAll )
{
	std::vector<AnimationClip>& clips = source.animationLib.clips;
	if( clipIndex >= clips.size() || bone >= source.GetBoneCount() )
		return false;

	AnimationClip& clip = clips[clipIndex];
	if( clip.layers.empty() )
	{
		clip.layers.push_back( AnimationClip::Layer{ "BaseLayer" } );
	}

	// Note: The keys go in the first layer. A channel that exists keeps its rotation order, and a new one uses XYZ
	std::vector<AnimationClip::Channel>& channels    = clip.layers[0].channels;
	auto                                 findChannel = [&channels, bone]( AnimationClip::Target target ) {
		return std::find_if( channels.begin(), channels.end(), [bone, target]( const AnimationClip::Channel& channel ) { return channel.bone == bone && channel.target == target; } );
	};
	const auto       rotationIt = findChannel( AnimationClip::Target::Rotation );
	const EulerOrder order      = rotationIt != channels.end() ? rotationIt->rotationOrder : EulerOrder::XYZ;

	// Note: The current pose is the rest pose with the channels over it, like in the sampling
	const ScaledTransform& rest          = source.skeleton.bones[bone].defaultTransform;
	const Vec3             restValues[3] = { rest.position, GetEulerFromQuat( rest.rotation, order ), rest.scale };
	Vec3                   current[3]    = { restValues[0], restValues[1], restValues[2] };
	for( const AnimationClip::Layer& layer : clip.layers )
	{
		for( const AnimationClip::Channel& channel : layer.channels )
		{
			if( channel.bone != bone )
				continue;

			const Vec3 value = channel.Sample( time );
			const bool bTurn = channel.target == AnimationClip::Target::Rotation && channel.rotationOrder != order;

			current[static_cast<int>( channel.target )] = bTurn ? GetEulerFromMatrix44( GetMatrix44FromEuler( value, channel.rotationOrder ), order ) : value;
		}
	}
	Vec3 wanted[3] = { local.position, GetEulerFromQuat( local.rotation, order ), local.scale };

	// Note: Adds the whole turns that bring the angle closest to the current one, so the key doesn't spin the long way
	wanted[1] = GetNearestTurn( wanted[1], current[1] );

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

		// Note: In a new channel, the axes without a curve keep the value of the rest pose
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
			if( bone != ModelSource::kNoIndex && channel.bone != bone )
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

bool ModelOperations::DeleteKeys( ModelSource& source, u64 clipIndex, u32 bone, i64 time )
{
	if( clipIndex >= source.animationLib.clips.size() )
		return false;

	bool bChanged = false;
	ForEachCurve( source.animationLib.clips[clipIndex], bone, [time, &bChanged]( AnimationClip::Curve& curve ) {
		const u64 count = curve.keys.size();
		std::erase_if( curve.keys, [time]( const AnimationClip::Key& key ) { return key.time == time; } );
		bChanged |= curve.keys.size() != count;
	} );
	return bChanged;
}

bool ModelOperations::MoveKeys( ModelSource& source, u64 clipIndex, u32 bone, i64 from, i64 to )
{
	if( clipIndex >= source.animationLib.clips.size() || from == to )
		return false;

	bool bChanged = false;
	ForEachCurve( source.animationLib.clips[clipIndex], bone, [from, to, &bChanged]( AnimationClip::Curve& curve ) {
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

u32 ModelOperations::SplitSubMesh( ModelSource& source, u32 meshIndex, u64 subMeshIndex )
{
	if( meshIndex >= source.meshes.size() || source.meshes[meshIndex].bone >= source.GetBoneCount() )
		return ModelSource::kNoIndex;

	const ModelSource::Mesh&       mesh  = source.meshes[meshIndex];
	const std::vector<std::string> slots = mesh.geometry.GetMaterialSlots();
	if( subMeshIndex >= slots.size() || slots.size() < 2 )
		return ModelSource::kNoIndex;

	// Note: Both meshes start with all the data, and then each one removes what it doesn't use
	const std::string slot = slots[subMeshIndex];
	ModelSource::Mesh split;
	split.name     = mesh.name + "_" + ( slot.empty() ? std::string( "default" ) : slot );
	split.geometry = mesh.geometry;
	split.skin     = mesh.skin;
	KeepPolygons( split.geometry, [&slot]( const Polygon& polygon ) { return polygon.materialSlot == slot; } );
	KeepPolygons( source.meshes[meshIndex].geometry, [&slot]( const Polygon& polygon ) { return polygon.materialSlot != slot; } );
	RemoveUnused( split.geometry );
	RemoveUnused( source.meshes[meshIndex].geometry );

	// Note: The new bone is at the same place as the mesh's bone, and bound like it
	const u32                      sourceBone = source.meshes[meshIndex].bone;
	const BoneData                 bone       = source.skeleton.bones[sourceBone];
	const ModelSource::BoneDetails details    = source.bones[sourceBone];
	split.bone                                = source.AddBone( split.name, bone.parent, bone.defaultTransform );
	source.bones[split.bone]                  = details;
	source.meshes.push_back( std::move( split ) );

	// Note: The new bone gets the same keys, so it moves like the mesh did
	const u32 added = static_cast<u32>( source.GetBoneCount() - 1 );
	for( AnimationClip& clip : source.animationLib.clips )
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
