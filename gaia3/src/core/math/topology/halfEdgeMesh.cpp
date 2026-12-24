#include "halfEdgeMesh.h"

#include <unordered_map>
#include <utility>

bool HalfEdgeMesh::Build( std::vector<Vec3> corners, const std::vector<std::vector<u32>>& faces )
{
	*this = HalfEdgeMesh();

	HalfEdgeMesh built;
	built.m_Corners = std::move( corners );
	built.m_CornerHalfEdges.assign( built.m_Corners.size(), kNoIndex );

	std::unordered_map<u64, u32> edges;
	for( const std::vector<u32>& face : faces )
	{
		const u32 sideCount = static_cast<u32>( face.size() );
		const u32 first     = built.GetHalfEdgeCount();
		if( sideCount < 3 )
			return false;

		for( u32 i = 0; i < sideCount; ++i )
		{
			const u32 from = face[i];
			const u32 to   = face[( i + 1 ) % sideCount];
			if( from >= built.GetCornerCount() || to >= built.GetCornerCount() || from == to )
				return false;

			// Note: Two faces can't use an edge in the same direction
			if( !edges.try_emplace( static_cast<u64>( from ) << 32 | to, first + i ).second )
				return false;

			built.m_HalfEdges.push_back( HalfEdge{ from, built.GetFaceCount(), first + ( i + 1 ) % sideCount, kNoIndex } );
			built.m_CornerHalfEdges[from] = first + i;
		}
		built.m_FaceHalfEdges.push_back( first );
	}

	for( const auto& [edge, halfEdge] : edges )
	{
		const auto twin = edges.find( edge << 32 | edge >> 32 );
		if( twin == edges.end() )
			return false;

		built.m_HalfEdges[halfEdge].twin = twin->second;
	}

	// Note: If two parts only touch at a corner, going around it wouldn't visit all its half-edges
	u32 visited = 0;
	for( u32 corner = 0; corner < built.GetCornerCount(); ++corner )
	{
		if( built.m_CornerHalfEdges[corner] == kNoIndex )
			return false;

		built.VisitCorner( corner, [&visited]( u32 ) { ++visited; } );
	}

	// Note: Euler's formula, which is only true for a closed solid in one piece without holes through it
	if( visited != built.GetHalfEdgeCount() || built.GetCornerCount() + built.GetFaceCount() != built.GetEdgeCount() + 2 )
		return false;

	*this = std::move( built );
	return true;
}

std::vector<u32> HalfEdgeMesh::GetFaceCorners( u32 face ) const
{
	std::vector<u32> corners;
	VisitFace( face, [this, &corners]( u32 halfEdge ) { corners.push_back( m_HalfEdges[halfEdge].corner ); } );
	return corners;
}

std::vector<Vec3> HalfEdgeMesh::GetFacePoints( u32 face ) const
{
	std::vector<Vec3> points;
	VisitFace( face, [this, &points]( u32 halfEdge ) { points.push_back( m_Corners[m_HalfEdges[halfEdge].corner] ); } );
	return points;
}
