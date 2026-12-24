#include "convexHull.h"

#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>

#include <algorithm>
#include <float.h>
#include <math.h>
#include <utility>

namespace
{
constexpr u32 kNoIndex = HalfEdgeMesh::kNoIndex;

// Note: How far, compared to the size of the solid, faces can be from flat and corners from a line to count as such
constexpr float kFlatness = 0.0005f;

float GetSize( const std::vector<Vec3>& points )
{
	BoundingBox bounds;
	for( const Vec3& point : points )
	{
		bounds.Add( point );
	}
	const Vec3 size = bounds.IsEmpty() ? Vec3::V_Zero : bounds.GetSize();
	return Max( Max( size.x, size.y ), size.z );
}

// Note: In doubles, as floats can't tell which way a thin triangle faces
struct FacePlane
{
	double x        = 0.0;
	double y        = 0.0;
	double z        = 0.0;
	double distance = 0.0;

	double GetSignedDistance( const Vec3& point ) const { return x * point.x + y * point.y + z * point.z - distance; }
};

// The QuickHull algorithm: starts from a tetrahedron, and each step adds the point that sticks out the most and replaces the faces that see
// it, until no point is outside. It works with triangles, and the ones that are flat together are merged at the end
class HullBuilder
{
public:
	HullBuilder( const std::vector<Vec3>& points, u32 pinnedCount )
	    : m_Points( points ), m_PinnedCount( pinnedCount ), m_Size( GetSize( points ) )
	{
	}

	bool Build( u32 maxCorners )
	{
		if( !MakeTetrahedron() )
			return false;

		u32 cornerCount = 4;
		u32 face        = FindFarthestFace();
		while( face != kNoIndex && cornerCount < maxCorners )
		{
			cornerCount += AddCorner( face ) ? 1 : 0;
			face = FindFarthestFace();
		}
		return true;
	}

	void MergeFlatFaces()
	{
		bool bMerged = true;
		while( bMerged )
		{
			bMerged = false;
			for( u32 i = 0; i < m_HalfEdges.size(); ++i )
			{
				bMerged |= m_HalfEdges[i].face != kNoIndex && i < m_HalfEdges[i].twin && MergeAcross( i );
			}
		}
	}

	void GetResult( std::vector<Vec3>& outCorners, std::vector<std::vector<u32>>& outFaces ) const
	{
		std::vector<u32> numbers( m_Points.size(), kNoIndex );
		for( const Face& face : m_Faces )
		{
			if( face.halfEdge == kNoIndex )
				continue;

			std::vector<u32>& corners = outFaces.emplace_back();
			for( const u32 point : GetLoop( face.halfEdge ) )
			{
				if( numbers[point] == kNoIndex )
				{
					numbers[point] = static_cast<u32>( outCorners.size() );
					outCorners.push_back( m_Points[point] );
				}
				corners.push_back( numbers[point] );
			}
		}
	}

private:
	struct Face
	{
		// Note: kNoIndex once the face is removed
		u32       halfEdge = kNoIndex;
		FacePlane plane;

		// Note: The points in front of this face. Each point is only in one face
		std::vector<u32> outside;
		u32              farthest         = kNoIndex;
		double           farthestPriority = 0.0;
		bool             bSeen            = false;
	};

	// Note: Measured from the first point, to keep the numbers small
	FacePlane MakePlane( const std::vector<u32>& loop ) const
	{
		const Vec3& origin = m_Points[loop[0]];
		FacePlane   plane;
		for( u64 i = 1; i + 1 < loop.size(); ++i )
		{
			const Vec3&  b   = m_Points[loop[i]];
			const Vec3&  c   = m_Points[loop[i + 1]];
			const double abx = static_cast<double>( b.x ) - origin.x;
			const double aby = static_cast<double>( b.y ) - origin.y;
			const double abz = static_cast<double>( b.z ) - origin.z;
			const double acx = static_cast<double>( c.x ) - origin.x;
			const double acy = static_cast<double>( c.y ) - origin.y;
			const double acz = static_cast<double>( c.z ) - origin.z;
			plane.x += aby * acz - abz * acy;
			plane.y += abz * acx - abx * acz;
			plane.z += abx * acy - aby * acx;
		}

		const double length = sqrt( plane.x * plane.x + plane.y * plane.y + plane.z * plane.z );
		if( length > 0.0 )
		{
			plane.x /= length;
			plane.y /= length;
			plane.z /= length;
		}

		double sum = 0.0;
		for( const u32 point : loop )
		{
			sum += plane.GetSignedDistance( m_Points[point] );
		}
		plane.distance = sum / static_cast<double>( loop.size() );
		return plane;
	}

	// Note: The points of a face's corners, in order
	std::vector<u32> GetLoop( u32 first ) const
	{
		std::vector<u32> loop;
		u32              halfEdge = first;
		do
		{
			loop.push_back( m_HalfEdges[halfEdge].corner );
			halfEdge = m_HalfEdges[halfEdge].next;
		} while( halfEdge != first );
		return loop;
	}

	u32 GetPrevious( u32 halfEdge ) const
	{
		u32 previous = halfEdge;
		while( m_HalfEdges[previous].next != halfEdge )
		{
			previous = m_HalfEdges[previous].next;
		}
		return previous;
	}

	void Link( u32 first, u32 second )
	{
		m_HalfEdges[first].twin  = second;
		m_HalfEdges[second].twin = first;
	}

	// Note: Reuses the place of a removed face when there is one. The half-edges of a triangle are next to each other
	u32 AddFace( u32 a, u32 b, u32 c )
	{
		u32 face = static_cast<u32>( m_Faces.size() );
		if( m_FreeFaces.empty() )
		{
			m_Faces.emplace_back();
			m_HalfEdges.resize( m_HalfEdges.size() + 3 );
		}
		else
		{
			face = m_FreeFaces.back();
			m_FreeFaces.pop_back();
		}

		const u32 first        = face * 3;
		m_Faces[face].halfEdge = first;
		m_Faces[face].plane    = MakePlane( { a, b, c } );
		m_HalfEdges[first]     = HalfEdgeMesh::HalfEdge{ a, face, first + 1, kNoIndex };
		m_HalfEdges[first + 1] = HalfEdgeMesh::HalfEdge{ b, face, first + 2, kNoIndex };
		m_HalfEdges[first + 2] = HalfEdgeMesh::HalfEdge{ c, face, first, kNoIndex };
		return face;
	}

	double GetPriority( u32 point, double distance ) const
	{
		// Note: No distance is larger than twice the size, so every pinned point goes before the others
		return point < m_PinnedCount ? distance + m_Size * 2.0 : distance;
	}

	// Note: Gives the point to the face it sticks out of the most, or to none when it is inside
	void GivePoint( u32 point, const std::vector<u32>& faces )
	{
		constexpr double kTouching = 2e-6;

		u32    best         = kNoIndex;
		double bestDistance = m_Size * kTouching;
		for( const u32 face : faces )
		{
			const double distance = m_Faces[face].plane.GetSignedDistance( m_Points[point] );
			if( distance > bestDistance )
			{
				best         = face;
				bestDistance = distance;
			}
		}
		if( best == kNoIndex )
			return;

		Face& face = m_Faces[best];
		face.outside.push_back( point );
		if( GetPriority( point, bestDistance ) > face.farthestPriority )
		{
			face.farthest         = point;
			face.farthestPriority = GetPriority( point, bestDistance );
		}
	}

	// Note: Takes both ends along the longest axis, the point farthest from that line, and the point farthest from those three
	bool MakeTetrahedron()
	{
		u32   a      = 0;
		u32   b      = 0;
		float widest = 0.0f;
		for( int axis = 0; axis < 3 && !m_Points.empty(); ++axis )
		{
			u32 low  = 0;
			u32 high = 0;
			for( u32 i = 0; i < m_Points.size(); ++i )
			{
				low  = m_Points[i][axis] < m_Points[low][axis] ? i : low;
				high = m_Points[i][axis] > m_Points[high][axis] ? i : high;
			}
			if( m_Points[high][axis] - m_Points[low][axis] > widest )
			{
				widest = m_Points[high][axis] - m_Points[low][axis];
				a      = low;
				b      = high;
			}
		}
		if( a == b )
			return false;

		u32        c         = a;
		float      farthest  = 0.0f;
		const Vec3 direction = ( m_Points[b] - m_Points[a] ) * Scalar( 1.0f / m_Points[a].Distance( m_Points[b] ) );
		for( u32 i = 0; i < m_Points.size(); ++i )
		{
			const float distance = Cross( direction, m_Points[i] - m_Points[a] ).Length();
			if( distance > farthest )
			{
				c        = i;
				farthest = distance;
			}
		}

		u32             d      = a;
		double          height = 0.0;
		const FacePlane plane  = MakePlane( { a, b, c } );
		for( u32 i = 0; i < m_Points.size(); ++i )
		{
			const double distance = plane.GetSignedDistance( m_Points[i] );
			if( fabs( distance ) > fabs( height ) )
			{
				d      = i;
				height = distance;
			}
		}

		// Note: Points this close to a plane don't make a solid
		constexpr double kMinThickness = 1e-5;
		if( farthest < m_Size * kMinThickness || fabs( height ) < m_Size * kMinThickness )
			return false;

		m_Thickness = fabs( height );
		if( height > 0.0 )
		{
			std::swap( b, c );
		}
		const u32              base  = AddFace( a, b, c );
		const std::vector<u32> sides = { AddFace( b, a, d ), AddFace( c, b, d ), AddFace( a, c, d ) };
		for( u32 i = 0; i < 3; ++i )
		{
			Link( base * 3 + i, sides[i] * 3 );
			Link( sides[i] * 3 + 1, sides[( i + 2 ) % 3] * 3 + 2 );
		}

		const std::vector<u32> faces = { base, sides[0], sides[1], sides[2] };
		for( u32 i = 0; i < m_Points.size(); ++i )
		{
			GivePoint( i, faces );
		}
		return true;
	}

	u32 FindFarthestFace() const
	{
		u32    best         = kNoIndex;
		double bestPriority = 0.0;
		for( u32 face = 0; face < m_Faces.size(); ++face )
		{
			if( m_Faces[face].farthestPriority > bestPriority )
			{
				best         = face;
				bestPriority = m_Faces[face].farthestPriority;
			}
		}
		return best;
	}

	// Note: Goes over the edges to every face that the point sees. The horizon is the border around them, in order, as half-edges of the
	// faces that stay
	void FindHorizon( u32 point, u32 entry )
	{
		constexpr double kCoplanar = 1e-10;

		const u32 face      = m_HalfEdges[entry].face;
		m_Faces[face].bSeen = true;
		m_Seen.push_back( face );

		u32 halfEdge = entry;
		do
		{
			const u32   twin   = m_HalfEdges[halfEdge].twin;
			const Face& across = m_Faces[m_HalfEdges[twin].face];
			if( !across.bSeen )
			{
				if( across.plane.GetSignedDistance( m_Points[point] ) > m_Size * kCoplanar )
				{
					FindHorizon( point, twin );
				}
				else
				{
					m_Horizon.push_back( twin );
				}
			}
			halfEdge = m_HalfEdges[halfEdge].next;
		} while( halfEdge != entry );
	}

	// Note: For a point almost on the surface, rounding can break the ring
	bool IsHorizonARing() const
	{
		std::vector<u32> corners;
		for( u64 i = 0; i < m_Horizon.size(); ++i )
		{
			const HalfEdgeMesh::HalfEdge& current = m_HalfEdges[m_Horizon[i]];
			const HalfEdgeMesh::HalfEdge& next    = m_HalfEdges[m_Horizon[( i + 1 ) % m_Horizon.size()]];
			if( m_HalfEdges[next.next].corner != current.corner )
				return false;

			corners.push_back( current.corner );
		}

		// Note: Sorted, so that a repeated corner is next to itself
		std::sort( corners.begin(), corners.end() );
		for( u64 i = 1; i < corners.size(); ++i )
		{
			if( corners[i] == corners[i - 1] )
				return false;
		}
		return corners.size() >= 3;
	}

	// Note: Adds the farthest point of the face. Returns false when the point is left out
	bool AddCorner( u32 fromFace )
	{
		const u32 point = m_Faces[fromFace].farthest;
		m_Seen.clear();
		m_Horizon.clear();
		FindHorizon( point, m_Faces[fromFace].halfEdge );

		if( !IsHorizonARing() )
		{
			for( const u32 face : m_Seen )
			{
				m_Faces[face].bSeen = false;
			}
			LeaveOut( point, fromFace );
			return false;
		}

		// Note: The edges are read first, as the new triangles reuse the places of the removed faces
		std::vector<std::pair<u32, u32>> edges;
		for( const u32 halfEdge : m_Horizon )
		{
			edges.emplace_back( m_HalfEdges[m_HalfEdges[halfEdge].next].corner, m_HalfEdges[halfEdge].corner );
		}

		std::vector<u32> orphans;
		for( const u32 seen : m_Seen )
		{
			orphans.insert( orphans.end(), m_Faces[seen].outside.begin(), m_Faces[seen].outside.end() );
			m_Faces[seen] = Face();
			m_FreeFaces.push_back( seen );
		}

		std::vector<u32> faces;
		for( u64 i = 0; i < edges.size(); ++i )
		{
			faces.push_back( AddFace( edges[i].first, edges[i].second, point ) );
			Link( faces[i] * 3, m_Horizon[i] );
		}
		for( u64 i = 0; i < faces.size(); ++i )
		{
			Link( faces[i] * 3 + 1, faces[( i + 1 ) % faces.size()] * 3 + 2 );
		}
		for( const u32 orphan : orphans )
		{
			if( orphan != point )
			{
				GivePoint( orphan, faces );
			}
		}
		return true;
	}

	void LeaveOut( u32 point, u32 fromFace )
	{
		Face&                  face    = m_Faces[fromFace];
		const std::vector<u32> outside = std::move( face.outside );
		face.outside.clear();
		face.farthest         = kNoIndex;
		face.farthestPriority = 0.0;
		for( const u32 other : outside )
		{
			if( other != point )
			{
				GivePoint( other, { fromFace } );
			}
		}
	}

	// Note: Whether the face turns left at the corner, or is almost straight there
	bool TurnsLeft( u32 previous, u32 corner, u32 next, const FacePlane& plane ) const
	{
		constexpr float kStraight = -1e-3f;
		const Vec3      before    = NormalizeSafe( m_Points[corner] - m_Points[previous] );
		const Vec3      after     = NormalizeSafe( m_Points[next] - m_Points[corner] );
		const Vec3      normal( static_cast<float>( plane.x ), static_cast<float>( plane.y ), static_cast<float>( plane.z ) );
		return Dot( Cross( before, after ), normal ) > kStraight;
	}

	// Note: For the corner where the half-edge starts. With fewer edges, removing this one would leave it in the middle of a line
	bool HasThreeEdges( u32 halfEdge ) const
	{
		u32 last = halfEdge;
		for( u32 i = 0; i < 3; ++i )
		{
			last = m_HalfEdges[m_HalfEdges[last].twin].next;
		}
		return last == halfEdge;
	}

	// Note: Removes the corner between this half-edge and the next one, which is between the same two faces
	void RemoveMiddleCorner( u32 halfEdge )
	{
		const u32 next       = m_HalfEdges[halfEdge].next;
		const u32 across     = m_HalfEdges[halfEdge].twin;
		const u32 nextAcross = m_HalfEdges[next].twin;

		m_HalfEdges[halfEdge].next   = m_HalfEdges[next].next;
		m_HalfEdges[nextAcross].next = m_HalfEdges[across].next;
		Link( halfEdge, nextAcross );

		m_Faces[m_HalfEdges[halfEdge].face].halfEdge   = halfEdge;
		m_Faces[m_HalfEdges[nextAcross].face].halfEdge = nextAcross;
		m_HalfEdges[next].face                         = kNoIndex;
		m_HalfEdges[across].face                       = kNoIndex;
	}

	// Note: Merges the two faces of an edge when they are flat together and the result is convex
	bool MergeAcross( u32 halfEdge )
	{
		const double flatDistance = m_Thickness * kFlatness;
		const u32    twin         = m_HalfEdges[halfEdge].twin;
		const u32    next         = m_HalfEdges[halfEdge].next;
		const u32    twinNext     = m_HalfEdges[twin].next;
		const u32    before       = GetPrevious( halfEdge );
		const u32    twinBefore   = GetPrevious( twin );
		const u32    face         = m_HalfEdges[halfEdge].face;
		const u32    twinFace     = m_HalfEdges[twin].face;

		std::vector<u32> loop;
		for( u32 i = next; i != halfEdge; i = m_HalfEdges[i].next )
		{
			loop.push_back( m_HalfEdges[i].corner );
		}
		for( u32 i = twinNext; i != twin; i = m_HalfEdges[i].next )
		{
			loop.push_back( m_HalfEdges[i].corner );
		}

		const FacePlane plane = MakePlane( loop );
		for( const u32 point : loop )
		{
			if( fabs( plane.GetSignedDistance( m_Points[point] ) ) > flatDistance )
				return false;
		}

		// Note: Checks both ends of the edge. If a corner goes away, the face across loses a side, and it needs at least three
		const u32 ends[2][2]     = { { before, twinNext }, { twinBefore, next } };
		bool      bRemoves[2]    = {};
		u32       acrossFaces[2] = {};
		for( u32 i = 0; i < 2; ++i )
		{
			const u32 previousPoint = m_HalfEdges[ends[i][0]].corner;
			const u32 point         = m_HalfEdges[ends[i][1]].corner;
			const u32 nextPoint     = m_HalfEdges[m_HalfEdges[ends[i][1]].next].corner;
			if( !TurnsLeft( previousPoint, point, nextPoint, plane ) )
				return false;

			bRemoves[i]    = HasThreeEdges( i == 0 ? halfEdge : twin );
			acrossFaces[i] = m_HalfEdges[m_HalfEdges[ends[i][1]].twin].face;
			if( bRemoves[i] )
			{
				const Vec3 along = NormalizeSafe( m_Points[nextPoint] - m_Points[previousPoint] );
				if( Cross( along, m_Points[point] - m_Points[previousPoint] ).Length() > flatDistance )
					return false;
			}
		}

		const u64 removed = ( bRemoves[0] ? 1 : 0 ) + ( bRemoves[1] ? 1 : 0 );
		const u64 lost    = removed == 2 && acrossFaces[0] == acrossFaces[1] ? 2 : 1;
		for( u32 i = 0; i < 2; ++i )
		{
			if( bRemoves[i] && GetLoop( m_Faces[acrossFaces[i]].halfEdge ).size() < 3 + lost )
				return false;
		}
		if( loop.size() < 3 + removed )
			return false;

		for( u32 i = twinNext; i != twin; i = m_HalfEdges[i].next )
		{
			m_HalfEdges[i].face = face;
		}
		m_HalfEdges[before].next     = twinNext;
		m_HalfEdges[twinBefore].next = next;
		m_Faces[face].halfEdge       = before;
		m_Faces[twinFace].halfEdge   = kNoIndex;
		m_HalfEdges[halfEdge].face   = kNoIndex;
		m_HalfEdges[twin].face       = kNoIndex;

		if( bRemoves[0] )
		{
			RemoveMiddleCorner( before );
		}
		if( bRemoves[1] )
		{
			// Note: The first call may have removed twinBefore
			RemoveMiddleCorner( GetPrevious( next ) );
		}
		return true;
	}

	const std::vector<Vec3>& m_Points;
	u32                      m_PinnedCount = 0;
	double                   m_Size        = 0.0;
	double                   m_Thickness   = 0.0;

	std::vector<HalfEdgeMesh::HalfEdge> m_HalfEdges;
	std::vector<Face>                   m_Faces;
	std::vector<u32>                    m_FreeFaces;

	// Note: The faces found by the last FindHorizon
	std::vector<u32> m_Seen;
	std::vector<u32> m_Horizon;
};
} // namespace

ConvexHull::ConvexHull( const std::vector<Vec3>& points, u32 maxCorners, u32 pinnedCount )
{
	HullBuilder builder( points, pinnedCount );
	if( !builder.Build( maxCorners ) )
		return;

	builder.MergeFlatFaces();

	std::vector<Vec3>             corners;
	std::vector<std::vector<u32>> faces;
	builder.GetResult( corners, faces );
	Build( std::move( corners ), faces );
}

ConvexHull ConvexHull::FromFaces( std::vector<Vec3> corners, const std::vector<std::vector<u32>>& faces )
{
	ConvexHull hull;
	if( !hull.Build( std::move( corners ), faces ) )
		return ConvexHull();

	// Note: Merging faces can leave a corner out of them by the tolerance, so this allows twice as much
	const float tolerance = GetSize( hull.GetCorners() ) * kFlatness * 2.0f;
	for( const Vec3& corner : hull.GetCorners() )
	{
		if( hull.GetSignedDistance( corner ) > tolerance )
			return ConvexHull();
	}
	for( u32 face = 0; face < hull.m_Mesh.GetFaceCount(); ++face )
	{
		for( const Vec3& corner : hull.m_Mesh.GetFacePoints( face ) )
		{
			if( hull.m_Planes[face].GetSignedDistance( corner ) < -tolerance )
				return ConvexHull();
		}
	}
	return hull.GetVolume() > 0.0f ? hull : ConvexHull();
}

bool ConvexHull::Build( std::vector<Vec3> corners, const std::vector<std::vector<u32>>& faces )
{
	m_Planes.clear();
	if( !m_Mesh.Build( std::move( corners ), faces ) )
		return false;

	for( u32 face = 0; face < m_Mesh.GetFaceCount(); ++face )
	{
		// Note: Measured from the first corner, as a float would lose the small differences between corners far from the origin
		const std::vector<Vec3> points = m_Mesh.GetFacePoints( face );
		Vec3                    normal = Vec3::V_Zero;
		for( u64 i = 1; i + 1 < points.size(); ++i )
		{
			normal += Cross( points[i] - points[0], points[i + 1] - points[0] );
		}
		const float length = normal.Length();
		normal             = length > 0.0f ? normal * Scalar( 1.0f / length ) : Vec3::V_Zero;

		float distance = -FLT_MAX;
		for( const Vec3& point : points )
		{
			distance = Max( distance, Dot( normal, point ) );
		}
		m_Planes.push_back( Plane( normal, distance ) );
	}
	return true;
}

BoundingBox ConvexHull::GetBounds() const
{
	BoundingBox bounds;
	for( const Vec3& corner : GetCorners() )
	{
		bounds.Add( corner );
	}
	return bounds;
}

float ConvexHull::GetVolume() const
{
	if( IsEmpty() )
		return 0.0f;

	// Note: Each face makes a pyramid with one of the corners
	const Vec3 origin = GetCorners()[0];
	float      volume = 0.0f;
	for( u32 face = 0; face < m_Mesh.GetFaceCount(); ++face )
	{
		const std::vector<Vec3> points = m_Mesh.GetFacePoints( face );
		for( u64 i = 1; i + 1 < points.size(); ++i )
		{
			volume += Dot( points[0] - origin, Cross( points[i] - origin, points[i + 1] - origin ) ) / 6.0f;
		}
	}
	return volume;
}

float ConvexHull::GetSignedDistance( const Vec3& point ) const
{
	float distance = -FLT_MAX;
	for( const Plane& plane : m_Planes )
	{
		distance = Max( distance, plane.GetSignedDistance( point ) );
	}
	return distance;
}

ConvexHull ConvexHull::Transformed( const Matrix44& matrix ) const
{
	std::vector<Vec3> corners;
	for( const Vec3& corner : GetCorners() )
	{
		corners.push_back( TransformPoint( matrix, corner ) );
	}

	const bool                    bMirrored = matrix.Determinant() < 0.0f;
	std::vector<std::vector<u32>> faces;
	for( u32 face = 0; face < m_Mesh.GetFaceCount(); ++face )
	{
		faces.push_back( m_Mesh.GetFaceCorners( face ) );
		if( bMirrored )
		{
			std::reverse( faces.back().begin(), faces.back().end() );
		}
	}

	ConvexHull hull;
	hull.Build( std::move( corners ), faces );
	return hull;
}
