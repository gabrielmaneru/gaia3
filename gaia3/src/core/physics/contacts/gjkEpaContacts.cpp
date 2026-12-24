#include "gjkEpaContacts.h"

#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/collider.h>
#include <core/physics/collider/triangleCollider.h>
#include <core/physics/contacts/faceClipping.h>
#include <core/physics/contacts/restingPoints.h>

#include <algorithm>
#include <cfloat>
#include <math.h>
#include <utility>

namespace
{
// Note: The weights that give the closest point to the origin on the line, plane or space through the simplex's points. A weight that
// isn't positive means the origin is past the side across from that point. All are 0 when the points are too flat
void FindWeights( Simplex& simplex )
{
	// Note: Relative to the size of the simplex, so small solids work too
	constexpr float kFlat = 1e-5f;

	float weights[Simplex::kMaxPoints] = {};
	float total                        = 0.0f;
	bool  bFlat                        = false;
	switch( simplex.count )
	{
	case 2:
	{
		const Vec3& a  = simplex.points[0].position;
		const Vec3  ab = simplex.points[1].position - a;

		// Note: Where the origin falls along the segment
		total      = ab.LengthSq();
		weights[1] = -a.Dot( ab );
		bFlat      = total < eps_12;
		break;
	}
	case 3:
	{
		const Vec3& a      = simplex.points[0].position;
		const Vec3& b      = simplex.points[1].position;
		const Vec3& c      = simplex.points[2].position;
		const Vec3  ab     = b - a;
		const Vec3  ac     = c - a;
		const Vec3  normal = Cross( ab, ac );

		// Note: The weight of each point is the area of the triangle between the origin and the opposite side
		total      = normal.LengthSq();
		weights[1] = normal.Dot( Cross( c, a ) );
		weights[2] = normal.Dot( Cross( a, b ) );
		bFlat      = total <= kFlat * kFlat * ab.LengthSq() * ac.LengthSq();
		break;
	}
	case 4:
	{
		const Vec3& a  = simplex.points[0].position;
		const Vec3  ab = simplex.points[1].position - a;
		const Vec3  ac = simplex.points[2].position - a;
		const Vec3  ad = simplex.points[3].position - a;

		// Note: The weight of each point is the volume of the tetrahedron between the origin and the opposite face
		total      = ab.Dot( Cross( ac, ad ) );
		weights[1] = -a.Dot( Cross( ac, ad ) );
		weights[2] = -a.Dot( Cross( ad, ab ) );
		weights[3] = -a.Dot( Cross( ab, ac ) );
		bFlat      = total * total <= kFlat * kFlat * ab.LengthSq() * ac.LengthSq() * ad.LengthSq();
		break;
	}
	}
	weights[0] = total - weights[1] - weights[2] - weights[3];

	for( u32 i = 0; i < simplex.count; ++i )
	{
		simplex.weights[i] = bFlat ? 0.0f : weights[i] / total;
	}
}

// Note: Keeps only the points needed for the simplex's closest point to the origin, with their weights
Simplex Reduce( Simplex simplex )
{
	if( simplex.count == 1 )
	{
		simplex.weights[0] = 1.0f;
		return simplex;
	}

	// Note: When a weight isn't positive, the closest point is on a side without that point
	FindWeights( simplex );
	Simplex nearest;
	float   nearestSq = FLT_MAX;
	for( u32 i = 0; i < simplex.count; ++i )
	{
		if( simplex.weights[i] > 0.0f )
			continue;

		Simplex side;
		for( u32 j = 0; j < simplex.count; ++j )
		{
			if( j != i )
			{
				side.points[side.count++] = simplex.points[j];
			}
		}
		side                   = Reduce( side );
		const float distanceSq = side.GetNearest().LengthSq();
		if( distanceSq < nearestSq )
		{
			nearest   = side;
			nearestSq = distanceSq;
		}
	}
	return nearest.count > 0 ? nearest : simplex;
}

// Note: For a round shape whose middle goes through a triangle. Neither has volume for EPA, and the way out of a triangle's edge would let
// the shape fall through the surface, so it always goes out of the front
Penetration GetFrontPenetration( const Collider& round, const RigidTransform& roundPose, const Triangle& front )
{
	Penetration penetration;
	penetration.normal = -front.GetNormal();

	SupportPointInfo deepest;
	GetTransformedSupportPoint( round, roundPose, penetration.normal, deepest );
	penetration.onFirst  = deepest.point;
	penetration.depth    = ( penetration.onFirst - front.a ).Dot( penetration.normal );
	penetration.onSecond = penetration.onFirst - penetration.normal * Scalar( penetration.depth );
	return penetration;
}

// Note: When two edges are parallel, gives the first one, seen straight from the second
bool GetRestingEdge( const ShapeFace& first, const ShapeFace& second, ShapeFace& outEdge )
{
	if( first.corners.size() != 2 || second.corners.size() != 2 )
		return false;

	const Vec3 along  = NormalizeSafe( first.GetCorner( 1 ) - first.GetCorner( 0 ) );
	const Vec3 across = NormalizeSafe( second.GetCorner( 1 ) - second.GetCorner( 0 ) );
	if( fabsf( along.Dot( across ) ) < ContactManifold::kSameNormalCos )
		return false;

	outEdge.corners = first.corners;
	outEdge.normal  = NormalizeSafe( first.normal - along * Scalar( along.Dot( first.normal ) ) );
	return true;
}

// Note: Finds the collider that the other one rests on, and the normal of its face or edge. False when neither has one
bool FindReference( const Collider& first, const RigidTransform& firstPose, const ShapeFace& firstPoints, const Collider& second, const RigidTransform& secondPose, const ShapeFace& secondPoints, ShapeFace& outReference, AxisSource& outSource )
{
	ShapeFace   firstFace;
	ShapeFace   secondFace;
	const float firstCos  = GetRestingFace( first, firstPose, firstPoints, firstFace ) ? firstFace.normal.Dot( firstPoints.normal ) : 0.0f;
	const float secondCos = GetRestingFace( second, secondPose, secondPoints, secondFace ) ? secondFace.normal.Dot( secondPoints.normal ) : 0.0f;

	// Note: The second collider has to be better by more than rounding, or two flat faces would swap the reference every step
	constexpr float kGain  = 1e-4f;
	const bool      bFirst = firstCos > secondCos - kGain;
	outSource              = bFirst ? AxisSource::FirstFace : AxisSource::SecondFace;
	if( firstCos == 0.0f && secondCos == 0.0f )
		return GetRestingEdge( firstPoints, secondPoints, outReference );

	outReference = std::move( bFirst ? firstFace : secondFace );
	return true;
}

bool HaveSameSide( const Epa::Face& first, const Epa::Face& second )
{
	u32 sameCount = 0;
	for( const u32 point : first.points )
	{
		for( const u32 other : second.points )
		{
			sameCount += point == other ? 1 : 0;
		}
	}
	return sameCount == 2;
}

void MoveOut( ShapeFace& points, const Vec3& normal, float radius )
{
	for( SupportPointInfo& corner : points.corners )
	{
		corner.point += normal * Scalar( radius );
	}
}
} // namespace

DifferencePoint DifferencePoint::GetFarthest( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const Vec3& direction )
{
	SupportPointInfo onFirst;
	SupportPointInfo onSecond;
	GetTransformedSupportPoint( first, firstPose, direction, onFirst );
	GetTransformedSupportPoint( second, secondPose, -direction, onSecond );
	return DifferencePoint{ onFirst.point - onSecond.point, onFirst.point, onSecond.point };
}

Vec3 Simplex::GetNearest() const
{
	Vec3 nearest = Vec3::V_Zero;
	for( u32 i = 0; i < count; ++i )
	{
		nearest += points[i].position * Scalar( weights[i] );
	}
	return nearest;
}

Gjk::Gjk( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose )
    : m_First( first ), m_FirstPose( firstPose ), m_Second( second ), m_SecondPose( secondPose )
{
	// Note: Any starting point works, and this one, along the line between the centers, is often close
	m_Simplex.points[0]  = DifferencePoint::GetFarthest( first, firstPose, second, secondPose, TransformPoint( secondPose, second.GetCentroid() ) - TransformPoint( firstPose, first.GetCentroid() ) );
	m_Simplex.weights[0] = 1.0f;
	m_Simplex.count      = 1;
}

void Gjk::Run( float maxDistance )
{
	while( Step() && m_LeastDistance <= maxDistance )
	{
	}
}

bool Gjk::Step()
{
	// Note: Smaller than rounding errors
	constexpr float kTouching = 1e-5f;
	const Vec3      nearest   = m_Simplex.GetNearest();
	const float     distance  = nearest.Length();
	m_bOverlapping            = m_Simplex.count == Simplex::kMaxPoints || distance < kTouching;
	if( m_bOverlapping )
		return false;

	// Note: The whole difference is behind the plane at its farthest point, so the origin is at least this far away
	const DifferencePoint farthest = DifferencePoint::GetFarthest( m_First, m_FirstPose, m_Second, m_SecondPose, -nearest );
	m_LeastDistance                = Max( m_LeastDistance, farthest.position.Dot( nearest ) / distance );
	for( u32 i = 0; i < m_Simplex.count; ++i )
	{
		if( m_Simplex.points[i].IsSamePair( farthest ) )
			return false;
	}

	Simplex next              = m_Simplex;
	next.points[next.count++] = farthest;
	next                      = Reduce( next );
	if( next.count < Simplex::kMaxPoints && next.GetNearest().Length() >= distance )
		return false;

	m_Simplex = next;
	return true;
}

void Gjk::GetClosestPoints( Vec3& outOnFirst, Vec3& outOnSecond ) const
{
	outOnFirst  = Vec3::V_Zero;
	outOnSecond = Vec3::V_Zero;
	for( u32 i = 0; i < m_Simplex.count; ++i )
	{
		outOnFirst += m_Simplex.points[i].onFirst * Scalar( m_Simplex.weights[i] );
		outOnSecond += m_Simplex.points[i].onSecond * Scalar( m_Simplex.weights[i] );
	}
}

Epa::Epa( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const Simplex& simplex )
    : m_First( first ), m_FirstPose( firstPose ), m_Second( second ), m_SecondPose( secondPose ), m_Points( simplex.points, simplex.points + simplex.count )
{
	constexpr float kMinTolerance = 1e-5f;
	constexpr float kRounding     = 5e-7f;
	m_Tolerance                   = Max( kMinTolerance, kRounding * Max( m_Points[0].onFirst.Length(), m_Points[0].onSecond.Length() ) );
	CompleteSimplex();

	// Note: The faces need the last point to be behind the first three
	const Vec3 start  = m_Points[0].position;
	const Vec3 normal = Cross( m_Points[1].position - start, m_Points[2].position - start );
	if( ( m_Points[3].position - start ).Dot( normal ) > 0.0f )
	{
		std::swap( m_Points[1], m_Points[2] );
	}
	AddFace( 0, 1, 2 );
	AddFace( 0, 3, 1 );
	AddFace( 1, 3, 2 );
	AddFace( 2, 3, 0 );
}

void Epa::Run()
{
	// Note: Two detailed hulls can need many steps, and by then the result is close enough
	constexpr u32 kMaxSteps = 64;
	for( u32 i = 0; i < kMaxSteps && Step(); ++i )
	{
	}
}

bool Epa::Step()
{
	// Note: When there is nothing past the nearest face, it is on the surface of the difference
	const Face            nearest  = GetNearestFace();
	const DifferencePoint farthest = DifferencePoint::GetFarthest( m_First, m_FirstPose, m_Second, m_SecondPose, nearest.normal );
	if( farthest.position.Dot( nearest.normal ) - nearest.distance <= m_Tolerance )
		return false;

	for( const DifferencePoint& point : m_Points )
	{
		if( point.IsSamePair( farthest ) )
			return false;
	}

	m_PreviousFaces = m_Faces;
	Expand( farthest );

	// Note: The nearest face can only move away. If it gets closer, rounding broke the polytope, so the previous faces are used
	if( GetNearestFace().distance < nearest.distance - m_Tolerance )
	{
		m_Faces = m_PreviousFaces;
		m_Points.pop_back();
		return false;
	}
	return true;
}

const Epa::Face& Epa::GetNearestFace() const
{
	return *std::min_element( m_Faces.begin(), m_Faces.end(), []( const Face& a, const Face& b ) { return a.distance < b.distance; } );
}

Penetration Epa::GetPenetration() const
{
	const Face& nearest = GetNearestFace();

	Penetration penetration;
	penetration.normal  = nearest.normal;
	penetration.depth   = Max( nearest.distance, 0.0f );
	const Vec3 toOrigin = nearest.normal * Scalar( nearest.distance );

	// Note: One flat side of the difference can be several faces, and the origin is only over one of them
	constexpr float kSameNormalCos = 0.9999f;
	float           best           = -FLT_MAX;
	for( const Face& face : m_Faces )
	{
		if( face.distance > nearest.distance + m_Tolerance || face.normal.Dot( nearest.normal ) < kSameNormalCos )
			continue;

		const DifferencePoint& a      = m_Points[face.points[0]];
		const DifferencePoint& b      = m_Points[face.points[1]];
		const DifferencePoint& c      = m_Points[face.points[2]];
		const Vec3             normal = Cross( b.position - a.position, c.position - a.position );
		const float            total  = normal.LengthSq();
		const float            onB    = normal.Dot( Cross( c.position - toOrigin, a.position - toOrigin ) ) / total;
		const float            onC    = normal.Dot( Cross( a.position - toOrigin, b.position - toOrigin ) ) / total;
		const float            onA    = 1.0f - onB - onC;
		const float            least  = Min( onA, Min( onB, onC ) );
		if( least > best )
		{
			best                 = least;
			penetration.onFirst  = a.onFirst * Scalar( onA ) + b.onFirst * Scalar( onB ) + c.onFirst * Scalar( onC );
			penetration.onSecond = a.onSecond * Scalar( onA ) + b.onSecond * Scalar( onB ) + c.onSecond * Scalar( onC );
		}
	}
	return penetration;
}

void Epa::CompleteSimplex()
{
	while( m_Points.size() < Simplex::kMaxPoints )
	{
		// Note: The directions that the current points don't cover yet, for a point, a line or a plane
		const size_t count          = m_Points.size();
		const Vec3   start          = m_Points[0].position;
		Vec3         directions[3]  = { Vec3::V_Right, Vec3::V_Up, Vec3::V_Back };
		u32          directionCount = 3;
		Vec3         along          = Vec3::V_Zero;
		Vec3         normal         = Vec3::V_Zero;
		if( count == 2 )
		{
			along = NormalizeSafe( m_Points[1].position - start, Vec3::V_Up );
			GetPerpendicularAxes( along, directions[0], directions[1] );
			directionCount = 2;
		}
		else if( count == 3 )
		{
			normal         = Cross( m_Points[1].position - start, m_Points[2].position - start );
			directions[0]  = NormalizeSafe( normal, Vec3::V_Up );
			directionCount = 1;
		}

		// Note: The farthest point from the current ones, looking both ways along each direction
		DifferencePoint farthest;
		float           farthestDistance = -FLT_MAX;
		for( u32 i = 0; i < directionCount; ++i )
		{
			for( u32 side = 0; side < 2; ++side )
			{
				const Vec3            way      = side == 0 ? directions[i] : -directions[i];
				const DifferencePoint point    = DifferencePoint::GetFarthest( m_First, m_FirstPose, m_Second, m_SecondPose, way );
				const Vec3            offset   = point.position - start;
				float                 distance = offset.LengthSq();
				if( count == 2 )
				{
					distance = Cross( offset, along ).LengthSq();
				}
				else if( count == 3 )
				{
					distance = fabsf( offset.Dot( normal ) );
				}

				if( distance > farthestDistance )
				{
					farthest         = point;
					farthestDistance = distance;
				}
			}
		}
		m_Points.push_back( farthest );
	}
}

void Epa::RemoveFrom( u64 index, const DifferencePoint& added )
{
	m_Faces[index].bRemoved = true;
	for( u64 i = 0; i < m_Faces.size(); ++i )
	{
		// Note: Faces on the same plane as the new point go too, as they could make faces without area
		const Face& face     = m_Faces[i];
		const bool  bInFront = added.position.Dot( face.normal ) - face.distance >= -m_Tolerance;
		if( bInFront && !face.bRemoved && HaveSameSide( face, m_Faces[index] ) )
		{
			RemoveFrom( i, added );
		}
	}
}

void Epa::Expand( const DifferencePoint& added )
{
	// Note: Only faces connected to the nearest one. On nearly flat parts, rounding can put a distant face in front of the point too, and
	// removing it would make a second hole
	RemoveFrom( static_cast<u64>( &GetNearestFace() - m_Faces.data() ), added );

	// Note: A side that only one removed face has is on the border of the hole
	std::vector<std::pair<u32, u32>> edges;
	size_t                           keptCount = 0;
	for( size_t f = 0; f < m_Faces.size(); ++f )
	{
		const Face face = m_Faces[f];
		if( !face.bRemoved )
		{
			m_Faces[keptCount++] = face;
			continue;
		}

		for( u32 i = 0; i < 3; ++i )
		{
			const u32 from = face.points[i];
			const u32 to   = face.points[( i + 1 ) % 3];
			if( std::erase( edges, std::pair( to, from ) ) == 0 )
			{
				edges.push_back( { from, to } );
			}
		}
	}
	m_Faces.resize( keptCount );

	// Note: The hole is closed with a face from each side of its border to the new point
	const u32 index = static_cast<u32>( m_Points.size() );
	m_Points.push_back( added );
	for( const auto& [from, to] : edges )
	{
		AddFace( from, to, index );
	}
}

void Epa::AddFace( u32 a, u32 b, u32 c )
{
	const Vec3& position = m_Points[a].position;

	Face face{ { a, b, c } };
	face.normal = NormalizeSafe( Cross( m_Points[b].position - position, m_Points[c].position - position ) );

	// Note: A face without area has no direction, so it can never be the nearest
	face.distance = face.normal == Vec3::V_Zero ? FLT_MAX : face.normal.Dot( position );
	m_Faces.push_back( face );
}

bool GetContact_ConvexConvex( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, ContactManifold& outManifold, float margin )
{
	outManifold = ContactManifold();

	// Note: GJK measures between the middles of round shapes, so their radius is added
	const float radius = first.GetRadius() + second.GetRadius();
	Gjk         gjk( first, firstPose, second, secondPose );
	gjk.Run( radius + margin );

	// Note: Only a plane with a collider on each side proves they are apart. Between two flat sides, GJK can stop near the origin without
	// finding one
	const float distance = gjk.GetSimplex().GetNearest().Length();
	const bool  bApart   = !gjk.IsOverlapping() && gjk.GetLeastDistance() > 0.0f;
	if( bApart && Max( distance, gjk.GetLeastDistance() ) > radius + margin )
		return false;

	// Note: The normal is the direction of the gap between the middles, or comes from EPA when they overlap. Two points closer than this
	// don't give a reliable direction
	constexpr float kMinDistance = 1e-4f;
	Penetration     penetration;
	if( bApart && distance > kMinDistance )
	{
		gjk.GetClosestPoints( penetration.onFirst, penetration.onSecond );
		penetration.normal = Normalize( penetration.onSecond - penetration.onFirst );
	}
	else if( second.GetType() == ColliderType::Triangle && first.GetRadius() > 0.0f )
	{
		penetration = GetFrontPenetration( first, firstPose, static_cast<const TriangleCollider&>( second ).GetTriangle().Transformed( secondPose ) );
	}
	else
	{
		Epa epa( first, firstPose, second, secondPose, gjk.GetSimplex() );
		epa.Run();
		penetration = epa.GetPenetration();
	}
	const Vec3& normal = penetration.normal;

	ShapeFace firstPoints;
	ShapeFace secondPoints;
	GetRestingPoints( first, firstPose, normal, firstPoints );
	GetRestingPoints( second, secondPose, -normal, secondPoints );

	ShapeFace  reference;
	AxisSource source = AxisSource::Edges;
	if( FindReference( first, firstPose, firstPoints, second, secondPose, secondPoints, reference, source ) )
	{
		// Note: Moved from the middle of a round shape out to its surface
		const bool            bFirstIsReference = source == AxisSource::FirstFace;
		ShapeFace&            incident          = bFirstIsReference ? secondPoints : firstPoints;
		const Collider&       other             = bFirstIsReference ? second : first;
		const RigidTransform& otherPose         = bFirstIsReference ? secondPose : firstPose;
		if( reference.corners.size() > 2 && other.IsCurved() )
		{
			// Note: On a curve, GJK's normal is a bit off, and would move the points to one side
			GetRestingPoints( other, otherPose, -reference.normal, incident );
		}
		MoveOut( reference, reference.normal, bFirstIsReference ? first.GetRadius() : second.GetRadius() );
		MoveOut( incident, -reference.normal, bFirstIsReference ? second.GetRadius() : first.GetRadius() );

		outManifold.normal = bFirstIsReference ? reference.normal : -reference.normal;
		AddClippedPoints( reference, incident, source, outManifold, margin );
		if( outManifold.pointCount > 0 )
			return true;
	}

	// Note: Crossing edges or corners have a single point, and it is always the same one
	const Vec3 onFirst  = penetration.onFirst + normal * Scalar( first.GetRadius() );
	const Vec3 onSecond = penetration.onSecond - normal * Scalar( second.GetRadius() );
	outManifold.normal  = normal;
	outManifold.AddPoint( onFirst, onSecond, ContactFeature() );
	return true;
}
