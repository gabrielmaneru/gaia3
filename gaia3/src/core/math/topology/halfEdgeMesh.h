#pragma once

#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

// The surface of a solid, made of flat faces with any number of sides. Each edge is two half-edges, one for each of its faces, which makes
// it easy to go from a face to its neighbors or around a corner
class HalfEdgeMesh
{
public:
	static constexpr u32 kNoIndex = ~0u;

	// Note: Goes from its corner to the next one, counterclockwise around its face seen from outside. The twin is the same edge in the neighbor
	// face, in the opposite direction
	struct HalfEdge
	{
		u32 corner = 0;
		u32 face   = 0;
		u32 next   = 0;
		u32 twin   = 0;
	};

	// Note: Each face is a list of corners, counterclockwise seen from outside. Returns false, and leaves it empty, when the faces don't make a
	// closed solid in one piece without holes through it
	bool Build( std::vector<Vec3> corners, const std::vector<std::vector<u32>>& faces );

	bool IsEmpty() const { return m_HalfEdges.empty(); }

	u32 GetCornerCount() const { return static_cast<u32>( m_Corners.size() ); }
	u32 GetFaceCount() const { return static_cast<u32>( m_FaceHalfEdges.size() ); }
	u32 GetEdgeCount() const { return GetHalfEdgeCount() / 2; }
	u32 GetHalfEdgeCount() const { return static_cast<u32>( m_HalfEdges.size() ); }

	const std::vector<Vec3>& GetCorners() const { return m_Corners; }
	const Vec3&              GetCorner( u32 corner ) const { return m_Corners[corner]; }
	const HalfEdge&          GetHalfEdge( u32 halfEdge ) const { return m_HalfEdges[halfEdge]; }

	// Note: The corner where the half-edge ends
	u32 GetEndCorner( u32 halfEdge ) const { return m_HalfEdges[m_HalfEdges[halfEdge].next].corner; }

	std::vector<u32>  GetFaceCorners( u32 face ) const;
	std::vector<Vec3> GetFacePoints( u32 face ) const;

	// Note: Calls visitFn( halfEdge ) for each side of the face, in order
	template <typename VisitFn>
	void VisitFace( u32 face, VisitFn&& visitFn ) const
	{
		u32 halfEdge = m_FaceHalfEdges[face];
		do
		{
			visitFn( halfEdge );
			halfEdge = m_HalfEdges[halfEdge].next;
		} while( halfEdge != m_FaceHalfEdges[face] );
	}

	// Note: Calls visitFn( halfEdge ) for each half-edge that starts at the corner. They end at its neighbors
	template <typename VisitFn>
	void VisitCorner( u32 corner, VisitFn&& visitFn ) const
	{
		u32 halfEdge = m_CornerHalfEdges[corner];
		do
		{
			visitFn( halfEdge );
			halfEdge = m_HalfEdges[m_HalfEdges[halfEdge].twin].next;
		} while( halfEdge != m_CornerHalfEdges[corner] );
	}

private:
	std::vector<Vec3>     m_Corners;
	std::vector<HalfEdge> m_HalfEdges;

	// Note: One half-edge of each face, and one that starts at each corner
	std::vector<u32> m_FaceHalfEdges;
	std::vector<u32> m_CornerHalfEdges;
};
