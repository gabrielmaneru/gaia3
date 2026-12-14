#include "collisionMesh.h"

#include <math/mathHelpers.h>

#include <map>
#include <math.h>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace
{
// Note: At the next corner of the same triangle
u32 GetNextIndex( const std::vector<u32>& indices, u32 i )
{
	return indices[i % 3 == 2 ? i - 2 : i + 1];
}

u64 MakeEdgeKey( u32 from, u32 to )
{
	return static_cast<u64>( from ) << 32 | to;
}
} // namespace

CollisionMesh::CollisionMesh( const std::vector<Vec3>& positions, const std::vector<u32>& indices, const Vec3& scale )
{
	// Note: Models repeat a position for each normal and UV, and triangles only share an edge once those are one
	std::map<std::tuple<float, float, float>, u32> merged;
	std::vector<Vec3>                              mergedPositions;
	std::vector<u32>                               mergedIndices;
	for( const Vec3& position : positions )
	{
		const Vec3 scaled          = position * scale;
		const auto [entry, bAdded] = merged.try_emplace( std::make_tuple( scaled.x, scaled.y, scaled.z ), static_cast<u32>( mergedPositions.size() ) );
		if( bAdded )
		{
			mergedPositions.push_back( scaled );
			m_Bounds.Add( scaled );
		}
		mergedIndices.push_back( entry->second );
	}

	// Note: A mirroring scale would leave the triangles facing in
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
	// Note: Neighbors that face the same side go along their edge in opposite directions
	std::unordered_map<u64, u32> triangles;
	for( u32 i = 0; i < indices.size(); ++i )
	{
		triangles[MakeEdgeKey( indices[i], GetNextIndex( indices, i ) )] = i / 3;
	}

	const float flatCos = cosf( ToRadians( 2.0f ) );
	m_Edges.assign( indices.size(), MeshEdge::Convex );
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
			m_Edges[i] = MeshEdge::Flat;
		}
		else if( normal.Dot( center - triangle.a ) > 0.0f )
		{
			m_Edges[i] = MeshEdge::Concave;
		}
	}
}

MeshEdge CollisionMesh::GetFarthestEdge( u32 triangle, const Vec3& direction ) const
{
	const Triangle shape     = GetTriangle( triangle );
	const float    along[3]  = { shape.a.Dot( direction ), shape.b.Dot( direction ), shape.c.Dot( direction ) };
	const float    tolerance = 0.001f * Max( shape.a.Distance( shape.b ), shape.a.Distance( shape.c ) );
	const float    farthest  = Max( along[0], Max( along[1], along[2] ) ) - tolerance;

	u32 farthestCorner = 0;
	for( u32 corner = 0; corner < 3; ++corner )
	{
		if( along[corner] >= farthest && along[( corner + 1 ) % 3] >= farthest )
			return GetEdge( triangle, corner );

		farthestCorner = along[corner] >= farthest ? corner : farthestCorner;
	}

	const MeshEdge after  = GetEdge( triangle, farthestCorner );
	const MeshEdge before = GetEdge( triangle, ( farthestCorner + 2 ) % 3 );
	return after == MeshEdge::Convex || before == MeshEdge::Convex ? MeshEdge::Convex : after;
}
