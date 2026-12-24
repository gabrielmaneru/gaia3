#include "collisionMesh.h"

#include <core/math/mathHelpers.h>

#include <map>
#include <math.h>
#include <unordered_map>
#include <utility>

namespace
{
// Note: The next corner of the same triangle
u32 GetNextIndex( const std::vector<u32>& indices, u32 i )
{
	return indices[i % 3 == 2 ? i - 2 : i + 1];
}

u64 MakeEdgeKey( u32 from, u32 to )
{
	return static_cast<u64>( from ) << 32 | to;
}

// Note: Any order works, as long as the map finds the same position again
struct PositionOrder
{
	bool operator()( const Vec3& a, const Vec3& b ) const
	{
		if( a.x != b.x )
			return a.x < b.x;
		if( a.y != b.y )
			return a.y < b.y;

		return a.z < b.z;
	}
};
} // namespace

CollisionMesh::CollisionMesh( const std::vector<Vec3>& positions, const std::vector<u32>& indices, const Vec3& scale )
{
	// Note: Models repeat a position for each normal and UV. They are merged so that triangles share their edges
	std::map<Vec3, u32, PositionOrder> merged;
	std::vector<Vec3>                  mergedPositions;
	std::vector<u32>                   mergedIndices;
	for( const Vec3& position : positions )
	{
		const Vec3 scaled          = position * scale;
		const auto [entry, bAdded] = merged.try_emplace( scaled, static_cast<u32>( mergedPositions.size() ) );
		if( bAdded )
		{
			mergedPositions.push_back( scaled );
			m_Bounds.Add( scaled );
		}
		mergedIndices.push_back( entry->second );
	}

	// Note: A scale that mirrors would turn the triangles inside out
	const bool       bMirrored = scale.x * scale.y * scale.z < 0.0f;
	std::vector<u32> kept;
	for( u64 i = 0; i + 2 < indices.size(); i += 3 )
	{
		const u32 a = mergedIndices[indices[i]];
		const u32 b = mergedIndices[indices[bMirrored ? i + 2 : i + 1]];
		const u32 c = mergedIndices[indices[bMirrored ? i + 1 : i + 2]];
		if( Triangle( mergedPositions[a], mergedPositions[b], mergedPositions[c] ).GetNormal() != Vec3::V_Zero )
		{
			kept.insert( kept.end(), { a, b, c } );
		}
	}

	m_Triangles.SetMesh( std::move( mergedPositions ), kept );
	FindEdges( kept );
}

void CollisionMesh::FindEdges( const std::vector<u32>& indices )
{
	// Note: Two neighbors that face the same way go along their shared edge in opposite directions
	std::unordered_map<u64, u32> triangles;
	for( u32 i = 0; i < indices.size(); ++i )
	{
		triangles[MakeEdgeKey( indices[i], GetNextIndex( indices, i ) )] = i / 3;
	}

	const float flatCos = cosf( ToRadians( 2.0f ) );
	m_Edges.assign( indices.size(), SurfaceEdge::Convex );
	for( u32 i = 0; i < indices.size(); ++i )
	{
		const auto across = triangles.find( MakeEdgeKey( GetNextIndex( indices, i ), indices[i] ) );
		if( across == triangles.end() )
			continue;

		const Triangle triangle = GetTriangle( i / 3 );
		const Triangle neighbor = GetTriangle( across->second );
		const Vec3     normal   = triangle.GetNormal();
		const Vec3     center   = ( neighbor.a + neighbor.b + neighbor.c ) * Scalar( 1.0f / 3.0f );
		if( normal.Dot( neighbor.GetNormal() ) > flatCos )
		{
			m_Edges[i] = SurfaceEdge::Flat;
		}
		else if( normal.Dot( center - triangle.a ) > 0.0f )
		{
			m_Edges[i] = SurfaceEdge::Concave;
		}
	}
}

SurfaceTriangle CollisionMesh::GetSurfaceTriangle( u32 triangle ) const
{
	const u32 first = triangle * 3;
	return SurfaceTriangle{ GetTriangle( triangle ), triangle, { m_Edges[first], m_Edges[first + 1], m_Edges[first + 2] } };
}
