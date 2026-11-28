#include "modelOperations.h"

#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace
{
Vec3 NormalizedOr( const Vec3& value, const Vec3& fallback )
{
	return value.LengthSq() > 1e-20f ? value.Normalized() : fallback;
}

// Note: Newell's method, which gives a sensible normal for any polygon, even one that isn't quite flat. Zero for a
// polygon with no area
Vec3 GetPolygonNormal( const PolygonMesh& mesh, const Polygon& polygon )
{
	Vec3 normal = Vec3::V_Zero;
	for( u32 i = 0; i < polygon.cornerCount; ++i )
	{
		const Vec3& current = mesh.positions[mesh.corners[polygon.firstCorner + i].position];
		const Vec3& next    = mesh.positions[mesh.corners[polygon.firstCorner + ( i + 1 ) % polygon.cornerCount].position];
		normal.x += ( current.y - next.y ) * ( current.z + next.z );
		normal.y += ( current.z - next.z ) * ( current.x + next.x );
		normal.z += ( current.x - next.x ) * ( current.y + next.y );
	}
	return NormalizedOr( normal, Vec3::V_Zero );
}

// Note: The angle the polygon makes at one of its corners, in radians
float GetCornerAngle( const PolygonMesh& mesh, const Polygon& polygon, u32 corner )
{
	const Vec3& position = mesh.positions[mesh.corners[polygon.firstCorner + corner].position];
	const Vec3& previous = mesh.positions[mesh.corners[polygon.firstCorner + ( corner + polygon.cornerCount - 1 ) % polygon.cornerCount].position];
	const Vec3& next     = mesh.positions[mesh.corners[polygon.firstCorner + ( corner + 1 ) % polygon.cornerCount].position];

	const Vec3 toPrevious = NormalizedOr( previous - position, Vec3::V_Zero );
	const Vec3 toNext     = NormalizedOr( next - position, Vec3::V_Zero );
	return acosf( Clamp( Dot( toPrevious, toNext ), -1.0f, 1.0f ) );
}

// Note: The outline with polygon added across a side they share, the outline running from → to along it and the
// polygon to → from. Where they share more sides than that one, the outline folds back on itself, those folds are taken
// out. Empty when either doesn't run along that side
std::vector<PolygonCorner> AddToOutline( const PolygonMesh& mesh, const std::vector<PolygonCorner>& outline, const Polygon& polygon, u32 from, u32 to )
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

	u32 start = polygon.cornerCount;
	for( u32 k = 0; k < polygon.cornerCount && start == polygon.cornerCount; ++k )
	{
		if( mesh.corners[polygon.firstCorner + k].position == to && mesh.corners[polygon.firstCorner + ( k + 1 ) % polygon.cornerCount].position == from )
		{
			start = k;
		}
	}

	if( side == count || start == polygon.cornerCount )
		return {};

	// Note: The outline from to round to from, then the polygon's corners between from and to
	std::vector<PolygonCorner> joined;
	for( u64 i = 1; i <= count; ++i )
	{
		joined.push_back( outline[( side + i ) % count] );
	}
	for( u32 k = 2; k < polygon.cornerCount; ++k )
	{
		joined.push_back( mesh.corners[polygon.firstCorner + ( start + k ) % polygon.cornerCount] );
	}

	// Note: A corner whose neighbours are the same position is the tip of a fold, it goes with the repeated neighbour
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

// Note: One polygon the fan can draw: at least three corners, none repeated, all turning the same way around the normal.
// A straight corner counts too
bool IsConvexOutline( const PolygonMesh& mesh, const std::vector<PolygonCorner>& outline, const Vec3& normal )
{
	if( outline.size() < 3 )
		return false;

	std::unordered_set<u32> positions;
	for( const PolygonCorner& corner : outline )
	{
		if( !positions.insert( corner.position ).second )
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

// Note: How a face's UVs follow its positions across its plane, from three of its corners. Drawing spreads UVs evenly
// across each triangle, so faces only look the same joined when their UVs follow one such mapping. Neighbours that
// share UVs along a side can still bend the texture there, like mirrored tiles, joined they would stretch it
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

	// Note: The UVs at the three corners, the rest follow from where a corner sits between them
	std::array<Vec2, 3> uvs;
};

// Note: Takes corners 0, 1 and the first after them that isn't in line with them. Not usable without such a corner, or
// when only some of those corners have UVs
PlanarUVMap GetPlanarUVMap( const PolygonMesh& mesh, const Polygon& polygon )
{
	PlanarUVMap map;
	auto        corner = [&]( u32 i ) -> const PolygonCorner& { return mesh.corners[polygon.firstCorner + i]; };
	if( polygon.cornerCount < 3 )
		return map;

	map.bHasUVs = corner( 0 ).uv != PolygonCorner::kNoIndex;
	map.origin  = mesh.positions[corner( 0 ).position];
	map.edge1   = mesh.positions[corner( 1 ).position] - map.origin;
	for( u32 i = 2; i < polygon.cornerCount; ++i )
	{
		map.edge2 = mesh.positions[corner( i ).position] - map.origin;
		map.dot11 = Dot( map.edge1, map.edge1 );
		map.dot12 = Dot( map.edge1, map.edge2 );
		map.dot22 = Dot( map.edge2, map.edge2 );
		map.det   = map.dot11 * map.dot22 - map.dot12 * map.dot12;
		if( map.det <= 1e-6f * map.dot11 * map.dot22 )
			continue;

		const std::array<u32, 3> corners = { 0, 1, i };
		for( u64 k = 0; k < corners.size(); ++k )
		{
			const u32 uv = corner( corners[k] ).uv;
			if( ( uv != PolygonCorner::kNoIndex ) != map.bHasUVs )
				return map;

			map.uvs[k] = map.bHasUVs ? mesh.uvs[uv] : Vec2::V_Zero;
		}
		map.bUsable = true;
		return map;
	}
	return map;
}

// Note: True when every corner's UV is where the mapping puts it, or neither has UVs. Files often write UVs to four
// decimals, so a little off still counts
bool FollowsPlanarUVMap( const PolygonMesh& mesh, const PlanarUVMap& map, const Polygon& polygon )
{
	if( !map.bUsable )
		return false;

	for( u32 i = 0; i < polygon.cornerCount; ++i )
	{
		const PolygonCorner& corner = mesh.corners[polygon.firstCorner + i];
		if( ( corner.uv != PolygonCorner::kNoIndex ) != map.bHasUVs )
			return false;
		if( !map.bHasUVs )
			continue;

		// Note: Where the position sits along the two edges, then the UV the same distance along theirs
		const Vec3   offset = mesh.positions[corner.position] - map.origin;
		const float  along1 = Dot( offset, map.edge1 );
		const float  along2 = Dot( offset, map.edge2 );
		const Scalar s( ( along1 * map.dot22 - along2 * map.dot12 ) / map.det );
		const Scalar t( ( along2 * map.dot11 - along1 * map.dot12 ) / map.det );
		const Vec2   error = map.uvs[0] + ( map.uvs[1] - map.uvs[0] ) * s + ( map.uvs[2] - map.uvs[0] ) * t - mesh.uvs[corner.uv];
		if( error.LengthSq() > 2e-3f * 2e-3f )
			return false;
	}
	return true;
}
// Note: The exact bits of a vector, so equal normals share one entry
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

// Note: Keeps the entries of stream that are used, in order, and returns each old index's new one, kNoIndex for dropped
template <typename T>
std::vector<u32> Compact( std::vector<T>& stream, const std::vector<bool>& bUsed )
{
	std::vector<u32> newIndex( stream.size(), PolygonCorner::kNoIndex );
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
	for( const PolygonCorner& corner : mesh.corners )
	{
		if( corner.normal != PolygonCorner::kNoIndex )
		{
			bUsed[corner.normal] = true;
		}
	}

	const u64              before   = mesh.normals.size();
	const std::vector<u32> newIndex = Compact( mesh.normals, bUsed );
	for( PolygonCorner& corner : mesh.corners )
	{
		if( corner.normal != PolygonCorner::kNoIndex )
		{
			corner.normal = newIndex[corner.normal];
		}
	}
	return before - mesh.normals.size();
}

// Note: Keeps the polygons keep says yes to, with their corners packed together again
void KeepPolygons( PolygonMesh& mesh, const std::function<bool( const Polygon& )>& keep )
{
	std::vector<Polygon>       polygons;
	std::vector<PolygonCorner> corners;
	for( const Polygon& polygon : mesh.polygons )
	{
		if( !keep( polygon ) )
			continue;

		Polygon kept     = polygon;
		kept.firstCorner = static_cast<u32>( corners.size() );
		corners.insert( corners.end(), mesh.corners.begin() + polygon.firstCorner, mesh.corners.begin() + polygon.firstCorner + polygon.cornerCount );
		polygons.push_back( std::move( kept ) );
	}
	mesh.polygons = std::move( polygons );
	mesh.corners  = std::move( corners );
}



// Note: The 3D cell a point falls in, on a grid size wide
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
		std::reverse( mesh.corners.begin() + polygon.firstCorner, mesh.corners.begin() + polygon.firstCorner + polygon.cornerCount );
	}

	for( Vec3& normal : mesh.normals )
	{
		normal = -normal;
	}
}

void ModelOperations::AutoSmooth( PolygonMesh& mesh, float smoothingAngle, const std::vector<u32>& polygonIndices )
{
	const bool bAll = polygonIndices.empty();

	// Note: Only the positions of the polygons being smoothed matter, and only the polygons around them need a normal,
	// so smoothing a few faces of a large model stays quick, like while a gizmo drags them
	std::vector<bool> bPositionNeeded( mesh.positions.size(), bAll );
	for( const u32 polygonIndex : polygonIndices )
	{
		if( polygonIndex >= mesh.polygons.size() )
			continue;

		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 corner = 0; corner < polygon.cornerCount; ++corner )
		{
			bPositionNeeded[mesh.corners[polygon.firstCorner + corner].position] = true;
		}
	}

	// Note: The polygon corners at each needed position, as polygon and corner within it, and those polygons' normals
	std::vector<std::vector<std::pair<u32, u32>>> cornersAtPosition( mesh.positions.size() );
	std::vector<Vec3>                             polygonNormals( mesh.polygons.size() );
	std::vector<bool>                             bNormalKnown( mesh.polygons.size(), false );
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 corner = 0; corner < polygon.cornerCount; ++corner )
		{
			const u32 position = mesh.corners[polygon.firstCorner + corner].position;
			if( !bPositionNeeded[position] )
				continue;

			cornersAtPosition[position].push_back( { polygonIndex, corner } );
			if( !bNormalKnown[polygonIndex] )
			{
				polygonNormals[polygonIndex] = GetPolygonNormal( mesh, polygon );
				bNormalKnown[polygonIndex]   = true;
			}
		}
	}

	// Note: A small allowance, so polygons exactly at the limit, or flat ones of the same plane, still count
	const float minimumCosine = cosf( ToRadians( Clamp( smoothingAngle, 0.0f, 180.0f ) ) ) - 1e-4f;

	std::unordered_map<std::array<u32, 3>, u32, BitsHasher> normalLookup;
	auto smoothPolygon = [&]( u32 polygonIndex ) {
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 corner = 0; corner < polygon.cornerCount; ++corner )
		{
			PolygonCorner& polygonCorner = mesh.corners[polygon.firstCorner + corner];

			Vec3 sum = Vec3::V_Zero;
			for( const auto& [otherPolygon, otherCorner] : cornersAtPosition[polygonCorner.position] )
			{
				if( Dot( polygonNormals[polygonIndex], polygonNormals[otherPolygon] ) >= minimumCosine )
				{
					sum += polygonNormals[otherPolygon] * Scalar( GetCornerAngle( mesh, mesh.polygons[otherPolygon], otherCorner ) );
				}
			}

			const Vec3 normal = NormalizedOr( sum, NormalizedOr( polygonNormals[polygonIndex], Vec3::V_Up ) );

			// Note: Equal normals share one entry, as OBJ files keep them
			const auto [lookupIt, bNew] = normalLookup.try_emplace( GetBits( normal ), static_cast<u32>( mesh.normals.size() ) );
			if( bNew )
			{
				mesh.normals.push_back( normal );
			}
			polygonCorner.normal = lookupIt->second;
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

	// Note: Each position goes to the first one kept within distance, found in its own and the 26 cells around it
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

	for( PolygonCorner& corner : mesh.corners )
	{
		corner.position = mergedInto[corner.position];
	}

	// Note: Corners that now sit on the same position as the one before them collapse into it
	for( Polygon& polygon : mesh.polygons )
	{
		std::vector<PolygonCorner> corners;
		for( u32 i = 0; i < polygon.cornerCount; ++i )
		{
			const PolygonCorner& corner = mesh.corners[polygon.firstCorner + i];
			if( corners.empty() || corners.back().position != corner.position )
			{
				corners.push_back( corner );
			}
		}
		while( corners.size() > 1 && corners.front().position == corners.back().position )
		{
			corners.pop_back();
		}

		std::copy( corners.begin(), corners.end(), mesh.corners.begin() + polygon.firstCorner );
		polygon.cornerCount = static_cast<u32>( corners.size() );
	}

	KeepPolygons( mesh, []( const Polygon& polygon ) { return polygon.cornerCount >= 3; } );

	// Note: The polygons around merged positions get new normals, the seam they closed may now be smooth
	std::vector<u32> touchedPolygons;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		for( u32 i = 0; i < polygon.cornerCount; ++i )
		{
			if( bTouched[mesh.corners[polygon.firstCorner + i].position] )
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
	for( const PolygonCorner& corner : mesh.corners )
	{
		bPositionUsed[corner.position] = true;
		if( corner.uv != PolygonCorner::kNoIndex )
		{
			bUVUsed[corner.uv] = true;
		}
	}

	const u64              before      = mesh.positions.size() + mesh.uvs.size();
	const std::vector<u32> newPosition = Compact( mesh.positions, bPositionUsed );
	const std::vector<u32> newUV       = Compact( mesh.uvs, bUVUsed );
	for( PolygonCorner& corner : mesh.corners )
	{
		corner.position = newPosition[corner.position];
		if( corner.uv != PolygonCorner::kNoIndex )
		{
			corner.uv = newUV[corner.uv];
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
	std::vector<PolygonCorner> corners;
	u64                        added = 0;
	for( u32 polygonIndex = 0; polygonIndex < mesh.polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = mesh.polygons[polygonIndex];
		auto           corner  = [&]( u32 i ) { return mesh.corners[polygon.firstCorner + i]; };
		if( !bCut[polygonIndex] || polygon.cornerCount <= 3 )
		{
			Polygon kept     = polygon;
			kept.firstCorner = static_cast<u32>( corners.size() );
			for( u32 i = 0; i < polygon.cornerCount; ++i )
			{
				corners.push_back( corner( i ) );
			}
			polygons.push_back( std::move( kept ) );
			continue;
		}

		if( outFirstTriangles != nullptr )
		{
			outFirstTriangles->push_back( static_cast<u32>( polygons.size() ) );
		}

		// Note: The same fan as PolygonMesh::BuildModelData, so nothing on screen moves
		for( u32 i = 1; i + 1 < polygon.cornerCount; ++i )
		{
			Polygon triangle     = polygon;
			triangle.firstCorner = static_cast<u32>( corners.size() );
			triangle.cornerCount = 3;
			corners.insert( corners.end(), { corner( 0 ), corner( i ), corner( i + 1 ) } );
			polygons.push_back( std::move( triangle ) );
		}
		added += polygon.cornerCount - 3;
	}

	if( added == 0 )
		return 0;

	mesh.polygons = std::move( polygons );
	mesh.corners  = std::move( corners );
	return added;
}

u64 ModelOperations::MergeFlatFaces( PolygonMesh& mesh, float flatAngle, float smoothingAngle, const std::vector<u32>& polygonIndices, std::vector<u32>* outJoinedPolygons )
{
	if( outJoinedPolygons != nullptr )
	{
		outJoinedPolygons->clear();
	}

	const u32 polygonCount = static_cast<u32>( mesh.polygons.size() );
	auto      getCorner    = [&mesh]( u32 polygonIndex, u32 corner ) -> const PolygonCorner& {
        const Polygon& polygon = mesh.polygons[polygonIndex];
        return mesh.corners[polygon.firstCorner + corner % polygon.cornerCount];
	};

	std::vector<Vec3> polygonNormals( polygonCount );
	for( u32 i = 0; i < polygonCount; ++i )
	{
		polygonNormals[i] = GetPolygonNormal( mesh, mesh.polygons[i] );
	}

	// Note: The polygons along each side, by its two positions, with the corner the side starts at
	std::unordered_map<u64, std::vector<std::pair<u32, u32>>> polygonsAtSide;
	auto getSideKey = []( u32 a, u32 b ) { return ( static_cast<u64>( Min( a, b ) ) << 32 ) | Max( a, b ); };
	for( u32 polygonIndex = 0; polygonIndex < polygonCount; ++polygonIndex )
	{
		for( u32 corner = 0; corner < mesh.polygons[polygonIndex].cornerCount; ++corner )
		{
			polygonsAtSide[getSideKey( getCorner( polygonIndex, corner ).position, getCorner( polygonIndex, corner + 1 ).position )].push_back( { polygonIndex, corner } );
		}
	}

	// Note: Two faces join across a side only when nothing else uses it, they run along it in opposite directions, and
	// they agree on everything that would otherwise show a seam
	const float minimumCosine = cosf( ToRadians( Clamp( flatAngle, 0.0f, 180.0f ) ) ) - 1e-5f;
	auto        canJoin       = [&]( u32 polygon, u32 corner, u32 other, u32 otherCorner ) {
        const Polygon& a = mesh.polygons[polygon];
        const Polygon& b = mesh.polygons[other];
        if( a.materialSlot != b.materialSlot )
            return false;
        if( Dot( polygonNormals[polygon], polygonNormals[other] ) < minimumCosine )
            return false;

        const PolygonCorner& from      = getCorner( polygon, corner );
        const PolygonCorner& to        = getCorner( polygon, corner + 1 );
        const PolygonCorner& otherFrom = getCorner( other, otherCorner );
        const PolygonCorner& otherTo   = getCorner( other, otherCorner + 1 );
        return from.position == otherTo.position && to.position == otherFrom.position && from.uv == otherTo.uv && to.uv == otherFrom.uv;
	};

	// Note: Each face's group, grown from the faces asked for, or from every face. A group keeps its outline as it grows,
	// a face only joins when the outline stays one convex polygon, so a shape that can't be one polygon becomes several
	std::vector<u32>                        groupOf( polygonCount, PolygonCorner::kNoIndex );
	std::vector<std::vector<u32>>           groups;
	std::vector<std::vector<PolygonCorner>> outlines;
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
		if( seed >= polygonCount || groupOf[seed] != PolygonCorner::kNoIndex )
			continue;

		const u32                  group     = static_cast<u32>( groups.size() );
		const Polygon&             first     = mesh.polygons[seed];
		const PlanarUVMap          uvMap     = GetPlanarUVMap( mesh, first );
		std::vector<u32>           members{ seed };
		std::vector<PolygonCorner> outline( mesh.corners.begin() + first.firstCorner, mesh.corners.begin() + first.firstCorner + first.cornerCount );
		groupOf[seed] = group;
		for( u64 next = 0; next < members.size(); ++next )
		{
			const u32 polygon = members[next];
			for( u32 corner = 0; corner < mesh.polygons[polygon].cornerCount; ++corner )
			{
				const u32   from    = getCorner( polygon, corner ).position;
				const u32   to      = getCorner( polygon, corner + 1 ).position;
				const auto& sharers = polygonsAtSide[getSideKey( from, to )];
				if( sharers.size() != 2 )
					continue;

				// Note: Compared with the first face too, so a gentle curve doesn't creep in a little at a time, and its UVs
				// have to carry on the first face's, so the texture isn't stretched
				const auto& [other, otherCorner] = sharers[0].first == polygon ? sharers[1] : sharers[0];
				if( other == polygon || groupOf[other] != PolygonCorner::kNoIndex || !canJoin( polygon, corner, other, otherCorner ) || Dot( polygonNormals[seed], polygonNormals[other] ) < minimumCosine )
					continue;
				if( !FollowsPlanarUVMap( mesh, uvMap, mesh.polygons[other] ) )
					continue;

				std::vector<PolygonCorner> joined = AddToOutline( mesh, outline, mesh.polygons[other], from, to );
				if( IsConvexOutline( mesh, joined, polygonNormals[seed] ) )
				{
					outline        = std::move( joined );
					groupOf[other] = group;
					members.push_back( other );
				}
			}
		}

		outlines.push_back( members.size() >= 2 ? std::move( outline ) : std::vector<PolygonCorner>() );
		groups.push_back( std::move( members ) );
	}

	// Note: Each joined group goes where its first face was, the rest of its faces go
	std::vector<Polygon>       polygons;
	std::vector<PolygonCorner> corners;
	std::vector<u32>           joinedPolygons;
	u64                        joinedAway = 0;
	for( u32 polygonIndex = 0; polygonIndex < polygonCount; ++polygonIndex )
	{
		const u32 group = groupOf[polygonIndex];
		if( group != PolygonCorner::kNoIndex && !outlines[group].empty() )
		{
			if( *std::min_element( groups[group].begin(), groups[group].end() ) != polygonIndex )
				continue;

			Polygon joined     = mesh.polygons[polygonIndex];
			joined.firstCorner = static_cast<u32>( corners.size() );
			joined.cornerCount = static_cast<u32>( outlines[group].size() );
			corners.insert( corners.end(), outlines[group].begin(), outlines[group].end() );
			joinedPolygons.push_back( static_cast<u32>( polygons.size() ) );
			polygons.push_back( std::move( joined ) );
			joinedAway += groups[group].size() - 1;
			continue;
		}

		Polygon kept     = mesh.polygons[polygonIndex];
		kept.firstCorner = static_cast<u32>( corners.size() );
		corners.insert( corners.end(), mesh.corners.begin() + mesh.polygons[polygonIndex].firstCorner, mesh.corners.begin() + mesh.polygons[polygonIndex].firstCorner + kept.cornerCount );
		polygons.push_back( std::move( kept ) );
	}

	if( joinedAway == 0 )
		return 0;

	mesh.polygons = std::move( polygons );
	mesh.corners  = std::move( corners );

	// Note: The corners the joined faces kept had normals made for the faces around the ones now gone, which the joined
	// face's fan would spread differently, so they get new ones from the faces as they are now. A model without normals
	// stays without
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
	// Note: Leave the node's space, transform in the model's, come back. The node's transform stays as it is
	for( u32 nodeIndex = 0; nodeIndex < asset.nodes.size(); ++nodeIndex )
	{
		const u32 geometry = asset.nodes[nodeIndex].geometry;
		if( geometry >= asset.geometries.size() )
			continue;

		const Matrix44 model = asset.GetGeometryMatrix( nodeIndex );
		asset.geometries[geometry].Transform( model.Inverse() * transform * model );
	}
}

void ModelOperations::FlipFaces( ModelAsset& asset )
{
	for( PolygonMesh& geometry : asset.geometries )
	{
		FlipFaces( geometry );
	}
}

void ModelOperations::AutoSmooth( ModelAsset& asset, float smoothingAngle )
{
	for( PolygonMesh& geometry : asset.geometries )
	{
		AutoSmooth( geometry, smoothingAngle );
	}
}

u64 ModelOperations::MergeByDistance( ModelAsset& asset, float distance, float smoothingAngle )
{
	u64 merged = 0;
	for( PolygonMesh& geometry : asset.geometries )
	{
		merged += MergeByDistance( geometry, distance, smoothingAngle );
	}
	return merged;
}

u64 ModelOperations::RemoveUnused( ModelAsset& asset )
{
	u64 removed = 0;
	for( PolygonMesh& geometry : asset.geometries )
	{
		removed += RemoveUnused( geometry );
	}
	return removed;
}

u64 ModelOperations::Triangulate( ModelAsset& asset )
{
	u64 added = 0;
	for( PolygonMesh& geometry : asset.geometries )
	{
		added += Triangulate( geometry );
	}
	return added;
}

u64 ModelOperations::MergeFlatFaces( ModelAsset& asset, float flatAngle, float smoothingAngle )
{
	u64 joined = 0;
	for( PolygonMesh& geometry : asset.geometries )
	{
		joined += MergeFlatFaces( geometry, flatAngle, smoothingAngle );
	}
	return joined;
}

bool ModelOperations::RenameNode( ModelAsset& asset, u64 nodeIndex, std::string_view name )
{
	if( nodeIndex >= asset.nodes.size() || asset.nodes[nodeIndex].name == name )
		return false;

	asset.nodes[nodeIndex].name = std::string( name );
	return true;
}

bool ModelOperations::DeleteNode( ModelAsset& asset, u64 nodeIndex )
{
	if( nodeIndex >= asset.nodes.size() )
		return false;

	const ModelNode removed = asset.nodes[nodeIndex];
	asset.nodes.erase( asset.nodes.begin() + static_cast<i64>( nodeIndex ) );
	for( ModelNode& node : asset.nodes )
	{
		// Note: A child takes over its parent's transform, so it stays where it was
		if( node.parent == nodeIndex )
		{
			node.parent    = removed.parent;
			node.transform = removed.transform * node.transform;
		}
		if( node.parent != ModelNode::kNoIndex && node.parent > nodeIndex )
		{
			--node.parent;
		}
	}

	if( removed.geometry < asset.geometries.size() )
	{
		asset.geometries.erase( asset.geometries.begin() + removed.geometry );
		for( ModelNode& node : asset.nodes )
		{
			if( node.geometry != ModelNode::kNoIndex && node.geometry > removed.geometry )
			{
				--node.geometry;
			}
		}
	}
	return true;
}

bool ModelOperations::SplitSubMesh( ModelAsset& asset, u64 nodeIndex, u64 subMeshIndex )
{
	if( nodeIndex >= asset.nodes.size() || asset.nodes[nodeIndex].geometry >= asset.geometries.size() )
		return false;

	PolygonMesh&                   source = asset.geometries[asset.nodes[nodeIndex].geometry];
	const std::vector<std::string> slots  = source.GetMaterialSlots();
	if( subMeshIndex >= slots.size() || slots.size() < 2 )
		return false;

	// Note: Both keep every stream, then each drops what it no longer uses
	const std::string slot  = slots[subMeshIndex];
	PolygonMesh       split = source;
	KeepPolygons( split, [&slot]( const Polygon& polygon ) { return polygon.materialSlot == slot; } );
	KeepPolygons( source, [&slot]( const Polygon& polygon ) { return polygon.materialSlot != slot; } );
	RemoveUnused( split );
	RemoveUnused( source );

	ModelNode node = asset.nodes[nodeIndex];
	node.name      = node.name + "_" + ( slot.empty() ? std::string( "default" ) : slot );
	node.geometry  = static_cast<u32>( asset.geometries.size() );
	asset.geometries.push_back( std::move( split ) );

	// Note: Inserted right after, so the nodes after it move down one
	const u32 newIndex = static_cast<u32>( nodeIndex + 1 );
	for( ModelNode& other : asset.nodes )
	{
		if( other.parent != ModelNode::kNoIndex && other.parent >= newIndex )
		{
			++other.parent;
		}
	}
	asset.nodes.insert( asset.nodes.begin() + newIndex, node );
	return true;
}