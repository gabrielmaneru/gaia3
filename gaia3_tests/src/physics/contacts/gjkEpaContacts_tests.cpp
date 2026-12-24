#include <core/math/conversions.h>
#include <core/math/geometry/closestPoint.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/convexHull.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/contacts/gjkEpaContacts.h>
#include <core/physics/contacts/satContacts.h>
#include <core/physics/shapes/polytope.h>

#include <gtest/gtest.h>

#include <cfloat>
#include <math.h>
#include <random>
#include <vector>

namespace
{
class RandomSolids
{
public:
	Vec3 MakeVector() { return Vec3( m_Unit( m_Random ), m_Unit( m_Random ), m_Unit( m_Random ) ); }
	Quat MakeRotation() { return GetQuatFromEuler( MakeVector() * Scalar( 180.0f ) ); }
	Vec3 MakeSizes() { return Vec3( 0.5f, 0.5f, 0.5f ) + MakeVector() * Scalar( 0.35f ); }

	RigidTransform MakePose( float reach ) { return RigidTransform( MakeVector() * Scalar( reach ), MakeRotation() ); }
	OrientedBox    MakeBox( float reach ) { return OrientedBox( MakeVector() * Scalar( reach ), GetMatrix33FromQuat( MakeRotation() ), MakeSizes() ); }

	ConvexHull MakeHull( u32 pointCount )
	{
		std::vector<Vec3> points;
		for( u32 i = 0; i < pointCount; ++i )
		{
			points.push_back( NormalizeSafe( MakeVector(), Vec3::V_Up ) );
		}
		return ConvexHull( points );
	}

private:
	std::mt19937                          m_Random = std::mt19937( 7 );
	std::uniform_real_distribution<float> m_Unit   = std::uniform_real_distribution<float>( -1.0f, 1.0f );
};

// Note: Only has what GJK and EPA use, to test them with any set of points
class CornersCollider : public Collider
{
public:
	explicit CornersCollider( const std::vector<Vec3>& corners )
	    : m_Corners( corners )
	{
	}

	explicit CornersCollider( const Polytope& polytope )
	    : m_Corners( polytope.vertices, polytope.vertices + polytope.vertexCount )
	{
	}

	ColliderType GetType() const override { return ColliderType::Hull; }
	void         GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override
	{
		Vec3 farthest = m_Corners[0];
		for( const Vec3& corner : m_Corners )
		{
			farthest = corner.Dot( direction ) > farthest.Dot( direction ) ? corner : farthest;
		}
		outSupport = { farthest };
	}
	bool Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override { return false; }

	MassProperties GetMassProperties() const override { return MassProperties(); }

private:
	std::vector<Vec3> m_Corners;
};

Gjk RunGjk( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose )
{
	Gjk gjk( first, firstPose, second, secondPose );
	gjk.Run( FLT_MAX );
	return gjk;
}

float GetReach( const Collider& collider, const RigidTransform& pose, const Vec3& direction )
{
	SupportPointInfo support;
	GetTransformedSupportPoint( collider, pose, direction, support );
	return support.point.Dot( direction );
}

// Note: How much the shapes overlap along a direction
float GetOverlap( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const Vec3& direction )
{
	return GetReach( first, firstPose, direction ) + GetReach( second, secondPose, -direction );
}

void ExpectClosest( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const Vec3& onFirst, const Vec3& onSecond )
{
	constexpr float kTolerance = 2e-4f;

	const Gjk gjk = RunGjk( first, firstPose, second, secondPose );
	Vec3      gjkOnFirst;
	Vec3      gjkOnSecond;
	gjk.GetClosestPoints( gjkOnFirst, gjkOnSecond );

	// Note: Only compares the distance, as several pairs of points can be the nearest
	const float distance = onFirst.Distance( onSecond );
	EXPECT_NEAR( gjkOnFirst.Distance( gjkOnSecond ), distance, kTolerance );
	if( distance > kTolerance )
	{
		EXPECT_FALSE( gjk.IsOverlapping() );
		EXPECT_LE( gjk.GetLeastDistance(), distance + kTolerance );
		EXPECT_TRUE( IsClose( Normalize( gjkOnSecond - gjkOnFirst ), Normalize( onSecond - onFirst ), 1e-3f + kTolerance / distance ) );
	}
}

// Note: The overlap along the normal and between the points is the depth, and no other direction has a smaller overlap
void ExpectPenetration( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const std::vector<Vec3>& directions )
{
	constexpr float kTolerance = 2e-4f;

	const Gjk gjk = RunGjk( first, firstPose, second, secondPose );
	ASSERT_TRUE( gjk.IsOverlapping() );
	Epa epa( first, firstPose, second, secondPose, gjk.GetSimplex() );
	epa.Run();

	const Penetration penetration = epa.GetPenetration();
	EXPECT_NEAR( penetration.normal.Length(), 1.0f, kTolerance );
	EXPECT_NEAR( GetOverlap( first, firstPose, second, secondPose, penetration.normal ), penetration.depth, kTolerance );
	EXPECT_TRUE( IsClose( penetration.onFirst - penetration.onSecond, penetration.normal * Scalar( penetration.depth ), kTolerance ) );
	for( const Vec3& direction : directions )
	{
		EXPECT_GE( GetOverlap( first, firstPose, second, secondPose, direction ), penetration.depth - kTolerance );
	}
}

std::vector<Vec3> GetBoxAxes( const OrientedBox& first, const OrientedBox& second )
{
	std::vector<Vec3> directions;
	for( int i = 0; i < 3; ++i )
	{
		directions.insert( directions.end(), { first.axes[i], -first.axes[i], second.axes[i], -second.axes[i] } );
		for( int j = 0; j < 3; ++j )
		{
			const Vec3 across = Cross( first.axes[i], second.axes[j] );
			if( across.Length() > 1e-3f )
			{
				directions.insert( directions.end(), { Normalize( across ), -Normalize( across ) } );
			}
		}
	}
	return directions;
}
} // namespace

TEST( GjkTests, ItsDistanceIsTheClosestPoints )
{
	RandomSolids random;
	for( u32 i = 0; i < 5000; ++i )
	{
		SCOPED_TRACE( i );
		const std::vector<Vec3> segment  = { random.MakeVector() * Scalar( 2.0f ), random.MakeVector() * Scalar( 2.0f ) };
		const std::vector<Vec3> other    = { random.MakeVector(), random.MakeVector() };
		const std::vector<Vec3> triangle = { random.MakeVector(), random.MakeVector(), random.MakeVector() };
		const OrientedBox       box      = random.MakeBox( 1.5f );

		Vec3 onFirst;
		Vec3 onSecond;
		GetClosestPoints( Segment( segment[0], segment[1] ), Segment( other[0], other[1] ), onFirst, onSecond );
		ExpectClosest( CornersCollider( segment ), RigidTransform::V_Identity, CornersCollider( other ), RigidTransform::V_Identity, onFirst, onSecond );
		GetClosestPoints( Segment( segment[0], segment[1] ), Triangle( triangle[0], triangle[1], triangle[2] ), onFirst, onSecond );
		ExpectClosest( CornersCollider( segment ), RigidTransform::V_Identity, CornersCollider( triangle ), RigidTransform::V_Identity, onFirst, onSecond );
		GetClosestPoints( Segment( segment[0], segment[1] ), box, onFirst, onSecond );
		ExpectClosest( CornersCollider( segment ), RigidTransform::V_Identity, CornersCollider( Polytope( box ) ), RigidTransform::V_Identity, onFirst, onSecond );
	}
}

TEST( GjkTests, ItStopsOnceTheyAreFarEnough )
{
	RandomSolids          random;
	const ConvexHull      hull = random.MakeHull( 32 );
	const CornersCollider corners( hull.GetCorners() );
	const RigidTransform  firstPose( Vec3( -5.0f, 0.3f, 0.0f ), Quat::V_Identity );
	const RigidTransform  secondPose( Vec3( 5.0f, 0.0f, 0.2f ), Quat::V_Identity );
	Gjk                   gjk( corners, firstPose, corners, secondPose );
	gjk.Run( 1.0f );
	EXPECT_GT( gjk.GetLeastDistance(), 1.0f );
	EXPECT_FALSE( gjk.IsOverlapping() );
	EXPECT_LE( gjk.GetLeastDistance(), RunGjk( corners, firstPose, corners, secondPose ).GetSimplex().GetNearest().Length() + 1e-4f );
}

TEST( EpaTests, BoxesMatchSat )
{
	RandomSolids random;
	u32          touching = 0;
	for( u32 i = 0; i < 5000; ++i )
	{
		SCOPED_TRACE( i );
		const OrientedBox     firstBox  = random.MakeBox( 0.6f );
		const OrientedBox     secondBox = random.MakeBox( 0.6f );
		const Polytope        first( firstBox );
		const Polytope        second( secondBox );
		const CornersCollider firstCorners( first );
		const CornersCollider secondCorners( second );

		LeastOverlap overlap;
		const bool   bTouching = GetLeastOverlapSAT( first, second, overlap );
		const Gjk    gjk       = RunGjk( firstCorners, RigidTransform::V_Identity, secondCorners, RigidTransform::V_Identity );
		ASSERT_EQ( gjk.IsOverlapping(), bTouching );
		if( !bTouching )
			continue;

		++touching;
		ExpectPenetration( firstCorners, RigidTransform::V_Identity, secondCorners, RigidTransform::V_Identity, GetBoxAxes( firstBox, secondBox ) );
		Epa epa( firstCorners, RigidTransform::V_Identity, secondCorners, RigidTransform::V_Identity, gjk.GetSimplex() );
		epa.Run();

		// Note: SAT can choose a face that is a bit deeper
		const Penetration penetration = epa.GetPenetration();
		EXPECT_LE( penetration.depth, overlap.depth + 1e-4f );
		EXPECT_GE( penetration.depth, overlap.depth * 0.95f - 0.0012f );
		if( overlap.depth - penetration.depth < 1e-6f )
		{
			EXPECT_TRUE( IsClose( penetration.normal, overlap.normal, 1e-3f ) );
		}
	}
	EXPECT_GT( touching, 3000u );
}

TEST( EpaTests, HullsPartTheShortestWay )
{
	RandomSolids random;
	for( u32 i = 0; i < 1000; ++i )
	{
		SCOPED_TRACE( i );
		const ConvexHull      firstHull  = random.MakeHull( 32 );
		const ConvexHull      secondHull = random.MakeHull( 24 );
		const CornersCollider firstCorners( firstHull.GetCorners() );
		const CornersCollider secondCorners( secondHull.GetCorners() );
		const RigidTransform  firstPose  = random.MakePose( 0.7f );
		const RigidTransform  secondPose = random.MakePose( 0.7f );
		if( !RunGjk( firstCorners, firstPose, secondCorners, secondPose ).IsOverlapping() )
			continue;

		std::vector<Vec3> directions;
		for( const Plane& plane : firstHull.GetPlanes() )
		{
			directions.push_back( firstPose.rotation.Rotate( plane.normal ) );
		}
		for( const Plane& plane : secondHull.GetPlanes() )
		{
			directions.push_back( -secondPose.rotation.Rotate( plane.normal ) );
		}
		for( u32 j = 0; j < 200; ++j )
		{
			directions.push_back( NormalizeSafe( random.MakeVector(), Vec3::V_Up ) );
		}
		ExpectPenetration( firstCorners, firstPose, secondCorners, secondPose, directions );

		// Note: Also tests a point and a segment, which are the middles of the round shapes
		const std::vector<Vec3> segment = { firstPose.position, firstPose.position + random.MakeVector() };
		const std::vector<Vec3> point   = { secondPose.position };
		if( RunGjk( CornersCollider( segment ), RigidTransform::V_Identity, secondCorners, secondPose ).IsOverlapping() )
		{
			ExpectPenetration( CornersCollider( segment ), RigidTransform::V_Identity, secondCorners, secondPose, directions );
		}
		ExpectPenetration( CornersCollider( point ), RigidTransform::V_Identity, secondCorners, secondPose, directions );
	}
}

TEST( EpaTests, BoxesInLineAndOfAnySizeWork )
{
	// Note: These cases have ties: the same center, faces that only touch, shared corners, and one shape much larger
	for( const float size : { 0.05f, 1.0f, 50.0f } )
	{
		for( const float other : { 0.05f, 1.0f, 50.0f } )
		{
			for( const Vec3& share : { Vec3::V_Zero, Vec3::V_Up, Vec3::V_One, Vec3( 0.5f, 0.5f, 0.0f ), Vec3( -1.0f, 0.2f, 0.999f ), Vec3( 0.0f, -0.9f, 0.0f ) } )
			{
				SCOPED_TRACE( testing::Message() << size << " " << other << " " << share.x << " " << share.y << " " << share.z );
				const OrientedBox firstBox( Vec3::V_Zero, Matrix33::V_Identity, Vec3( size, size, size ) );
				const OrientedBox secondBox( share * Scalar( size + other ), Matrix33::V_Identity, Vec3( other, other, other ) );
				const Polytope    first( firstBox );
				const Polytope    second( secondBox );
				if( RunGjk( CornersCollider( first ), RigidTransform::V_Identity, CornersCollider( second ), RigidTransform::V_Identity ).IsOverlapping() )
				{
					ExpectPenetration( CornersCollider( first ), RigidTransform::V_Identity, CornersCollider( second ), RigidTransform::V_Identity, GetBoxAxes( firstBox, secondBox ) );
				}
				else
				{
					EXPECT_TRUE( share == Vec3::V_Up || share == Vec3::V_One || share.x == -1.0f );
				}
			}
		}
	}
}

TEST( EpaTests, ItStaysClosedOnACurve )
{
	// Note: A curve always has one more point, so the faces of the polytope end up almost flat against each other
	RandomSolids random;
	u32          overlapping = 0;
	for( u32 i = 0; i < 10000; ++i )
	{
		SCOPED_TRACE( i );
		const CylinderCollider cylinder( 0.25f, 0.2f );
		const RigidTransform   firstPose  = random.MakePose( 0.2f );
		const RigidTransform   secondPose = random.MakePose( 0.2f );
		const Gjk              gjk        = RunGjk( cylinder, firstPose, cylinder, secondPose );
		if( !gjk.IsOverlapping() )
			continue;

		++overlapping;
		Epa epa( cylinder, firstPose, cylinder, secondPose, gjk.GetSimplex() );
		epa.Run();
		ASSERT_LE( epa.GetFaces().size(), 2 * epa.GetPoints().size() - 4 );

		// Note: Curves are a bit less exact than corners, as EPA stops when the rounding is larger than the progress
		constexpr float   kTolerance  = 0.002f;
		const Penetration penetration = epa.GetPenetration();
		EXPECT_NEAR( GetOverlap( cylinder, firstPose, cylinder, secondPose, penetration.normal ), penetration.depth, kTolerance );
		for( u32 j = 0; j < 50; ++j )
		{
			EXPECT_GE( GetOverlap( cylinder, firstPose, cylinder, secondPose, NormalizeSafe( random.MakeVector(), Vec3::V_Up ) ), penetration.depth - kTolerance );
		}
	}
	EXPECT_GT( overlapping, 5000u );
}
