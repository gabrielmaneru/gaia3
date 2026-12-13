#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/colliderShape.h>
#include <physics/collisionMesh.h>
#include <physics/queries/shapeQueries.h>

#include <gtest/gtest.h>

#include <cfloat>
#include <math.h>
#include <random>
#include <vector>

namespace
{
constexpr float kTolerance = 1e-3f;

ColliderShape MakeSphere( float radius )
{
	ColliderShape shape;
	shape.type   = ColliderType::Sphere;
	shape.radius = radius;
	return shape;
}

ColliderShape MakeBox( const Vec3& halfSize )
{
	ColliderShape shape;
	shape.type     = ColliderType::Box;
	shape.halfSize = halfSize;
	return shape;
}

ColliderShape MakeCapsule( float radius, float halfHeight )
{
	ColliderShape shape;
	shape.type       = ColliderType::Capsule;
	shape.radius     = radius;
	shape.halfHeight = halfHeight;
	return shape;
}

ColliderShape MakeMesh( const std::vector<Vec3>& positions, const std::vector<u32>& indices )
{
	ColliderShape shape;
	shape.type = ColliderType::Mesh;
	shape.mesh = new_shared<CollisionMesh>( positions, indices );
	return shape;
}

ColliderShape MakeBoxMesh( const Vec3& halfSize )
{
	std::vector<Vec3> positions;
	for( int i = 0; i < 8; ++i )
	{
		positions.push_back( halfSize * Vec3( i & 1 ? 1.0f : -1.0f, i & 2 ? 1.0f : -1.0f, i & 4 ? 1.0f : -1.0f ) );
	}
	return MakeMesh( positions, { 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6 } );
}

// Note: Facing up at height 0, of squares one unit across, with a wall facing back along X at its end
ColliderShape MakeFloorAndWall()
{
	std::vector<Vec3> positions;
	std::vector<u32>  indices;
	auto              addSquare = [&]( const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d ) {
		const u32 first = static_cast<u32>( positions.size() );
		positions.insert( positions.end(), { a, b, c, d } );
		indices.insert( indices.end(), { first, first + 1, first + 2, first, first + 2, first + 3 } );
	};
	for( int i = 0; i < 64; ++i )
	{
		const float x = static_cast<float>( i % 8 ) - 4.0f;
		const float z = static_cast<float>( i / 8 ) - 4.0f;
		addSquare( Vec3( x, 0.0f, z ), Vec3( x, 0.0f, z + 1.0f ), Vec3( x + 1.0f, 0.0f, z + 1.0f ), Vec3( x + 1.0f, 0.0f, z ) );
	}
	addSquare( Vec3( 4.0f, 0.0f, -4.0f ), Vec3( 4.0f, 0.0f, 4.0f ), Vec3( 4.0f, 4.0f, 4.0f ), Vec3( 4.0f, 4.0f, -4.0f ) );
	return MakeMesh( positions, indices );
}

RigidTransform At( float x, float y, float z, const Vec3& degrees = Vec3::V_Zero )
{
	return RigidTransform( Vec3( x, y, z ), GetQuatFromEuler( degrees ) );
}

RigidTransform Move( const RigidTransform& pose, const Vec3& offset )
{
	return RigidTransform( pose.position + offset, pose.rotation );
}

void ExpectHit( const RayHit& hit, float distance, const Vec3& point, const Vec3& normal )
{
	EXPECT_NEAR( hit.distance, distance, kTolerance );
	EXPECT_TRUE( IsClose( hit.point, point, kTolerance ) ) << hit.point.x << " " << hit.point.y << " " << hit.point.z;
	EXPECT_TRUE( IsClose( hit.normal, normal, kTolerance ) ) << hit.normal.x << " " << hit.normal.y << " " << hit.normal.z;
}

class RandomShapes
{
public:
	float MakeUnit() { return m_Unit( m_Random ); }
	float MakeSize() { return 0.5f + 0.3f * MakeUnit(); }
	Vec3  MakeVector() { return Vec3( MakeUnit(), MakeUnit(), MakeUnit() ); }
	Vec3  MakeSizes() { return Vec3( MakeSize(), MakeSize(), MakeSize() ); }

	ColliderShape MakeShape( ColliderType type )
	{
		ColliderShape shape;
		shape.type       = type;
		shape.halfSize   = MakeSizes();
		shape.radius     = MakeSize() * 0.7f;
		shape.halfHeight = MakeSize();
		return shape;
	}

	RigidTransform MakePose( float reach ) { return RigidTransform( MakeVector() * Scalar( reach ), GetQuatFromEuler( MakeVector() * Scalar( 180.0f ) ) ); }

	// Note: At about the origin from a place, so many hit and many pass by
	Vec3 MakeDirection( const Vec3& from ) { return Normalize( MakeVector() * Scalar( 1.5f ) - from ); }

private:
	std::mt19937                          m_Random = std::mt19937( 5 );
	std::uniform_real_distribution<float> m_Unit   = std::uniform_real_distribution<float>( -1.0f, 1.0f );
};
} // namespace

TEST( ShapeQueriesTests, ARayStopsAtItsLengthAndAtTheFrontOfAMesh )
{
	const Ray ray( Vec3( 0.0f, 5.0f, 0.0f ), Vec3::V_Down );
	RayHit    hit;
	ASSERT_TRUE( RaycastShape( ray, 4.0f, MakeBox( Vec3::V_One ), RigidTransform::V_Identity, hit ) );
	ExpectHit( hit, 4.0f, Vec3::V_Up, Vec3::V_Up );
	EXPECT_FALSE( RaycastShape( ray, 3.9f, MakeBox( Vec3::V_One ), RigidTransform::V_Identity, hit ) );
	ASSERT_TRUE( RaycastShape( ray, 10.0f, MakeCapsule( 0.5f, 1.0f ), RigidTransform::V_Identity, hit ) );
	EXPECT_NEAR( hit.distance, 3.5f, kTolerance );

	const ColliderShape  floor = MakeFloorAndWall();
	const RigidTransform moved = At( 0.0f, 2.0f, 0.0f, Vec3( 0.0f, 90.0f, 0.0f ) );
	ASSERT_TRUE( RaycastShape( Ray( Vec3( 0.3f, 5.0f, 0.2f ), Vec3::V_Down ), 10.0f, floor, moved, hit ) );
	ExpectHit( hit, 3.0f, Vec3( 0.3f, 2.0f, 0.2f ), Vec3::V_Up );
	EXPECT_FALSE( RaycastShape( Ray( Vec3( 0.3f, 5.0f, 0.2f ), Vec3::V_Down ), 2.9f, floor, moved, hit ) );
	EXPECT_FALSE( RaycastShape( Ray( Vec3( 0.3f, -5.0f, 0.2f ), Vec3::V_Up ), 10.0f, floor, moved, hit ) );

	ColliderShape empty;
	empty.type = ColliderType::Mesh;
	EXPECT_FALSE( RaycastShape( ray, 10.0f, empty, RigidTransform::V_Identity, hit ) );
	EXPECT_FALSE( CastShape( MakeSphere( 1.0f ), At( 0.0f, 5.0f, 0.0f ), Vec3::V_Down, 10.0f, empty, RigidTransform::V_Identity, hit ) );
}

TEST( ShapeQueriesTests, AMovingShapeStopsWhereItTouches )
{
	const Vec3 right = Vec3::V_Right;
	RayHit     hit;
	ASSERT_TRUE( CastShape( MakeSphere( 0.5f ), At( -5.0f, 0.0f, 0.0f ), right, 10.0f, MakeSphere( 1.0f ), RigidTransform::V_Identity, hit ) );
	ExpectHit( hit, 3.5f, Vec3( -1.0f, 0.0f, 0.0f ), -right );

	ASSERT_TRUE( CastShape( MakeSphere( 0.5f ), At( -5.0f, 0.3f, 0.2f ), right, 10.0f, MakeBox( Vec3::V_One ), RigidTransform::V_Identity, hit ) );
	ExpectHit( hit, 3.5f, Vec3( -1.0f, 0.3f, 0.2f ), -right );

	// Note: The same the other way around, where the box moves
	ASSERT_TRUE( CastShape( MakeBox( Vec3::V_One ), At( -5.0f, 0.0f, 0.0f ), right, 10.0f, MakeSphere( 0.5f ), At( 0.0f, 0.3f, 0.2f ), hit ) );
	ExpectHit( hit, 3.5f, Vec3( -0.5f, 0.3f, 0.2f ), -right );

	// Note: A box that lands flat gives the middle of what touches
	ASSERT_TRUE( CastShape( MakeBox( Vec3::V_One ), At( 1.0f, 6.0f, 0.0f ), Vec3::V_Down, 10.0f, MakeBox( Vec3::V_One ), RigidTransform::V_Identity, hit ) );
	ExpectHit( hit, 4.0f, Vec3( 0.5f, 1.0f, 0.0f ), Vec3::V_Up );

	// Note: One edge across another
	ASSERT_TRUE( CastShape( MakeBox( Vec3::V_One ), At( 0.0f, 6.0f, 0.0f, Vec3( 45.0f, 0.0f, 0.0f ) ), Vec3::V_Down, 10.0f, MakeBox( Vec3::V_One ), At( 0.0f, 0.0f, 0.0f, Vec3( 0.0f, 0.0f, 45.0f ) ), hit ) );
	ExpectHit( hit, 6.0f - 2.0f * sqrtf( 2.0f ), Vec3( 0.0f, sqrtf( 2.0f ), 0.0f ), Vec3::V_Up );

	// Note: Too short, to the side and behind
	EXPECT_FALSE( CastShape( MakeSphere( 0.5f ), At( -5.0f, 0.0f, 0.0f ), right, 3.4f, MakeSphere( 1.0f ), RigidTransform::V_Identity, hit ) );
	EXPECT_FALSE( CastShape( MakeBox( Vec3::V_One ), At( -5.0f, 2.1f, 0.0f ), right, 10.0f, MakeBox( Vec3::V_One ), RigidTransform::V_Identity, hit ) );
	EXPECT_FALSE( CastShape( MakeBox( Vec3::V_One ), At( -5.0f, 0.0f, 0.0f ), -right, 10.0f, MakeBox( Vec3::V_One ), RigidTransform::V_Identity, hit ) );
}

TEST( ShapeQueriesTests, OneThatAlreadyTouchesOnlyHitsMovingFurtherIn )
{
	const ColliderShape floor     = MakeBox( Vec3( 10.0f, 1.0f, 10.0f ) );
	const ColliderShape meshFloor = MakeFloorAndWall();
	for( const ColliderShape& shape : { MakeSphere( 0.5f ), MakeBox( Vec3( 0.5f, 0.5f, 0.5f ) ), MakeCapsule( 0.3f, 0.2f ) } )
	{
		// Note: As deep as the solver leaves bodies at rest
		const RigidTransform resting = At( 0.2f, 0.495f, 0.1f );
		for( const bool bMesh : { false, true } )
		{
			const ColliderShape& other     = bMesh ? meshFloor : floor;
			const RigidTransform otherPose = bMesh ? RigidTransform::V_Identity : At( 0.0f, -1.0f, 0.0f );

			RayHit hit;
			ASSERT_TRUE( ShapesTouch( shape, resting, other, otherPose ) );
			ASSERT_TRUE( CastShape( shape, resting, Normalize( Vec3( 1.0f, -0.1f, 0.0f ) ), 2.0f, other, otherPose, hit ) );
			EXPECT_EQ( hit.distance, 0.0f );
			EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Up, kTolerance ) );
			EXPECT_FALSE( CastShape( shape, resting, Vec3::V_Right, 2.0f, other, otherPose, hit ) );
			EXPECT_FALSE( CastShape( shape, resting, Vec3::V_Up, 2.0f, other, otherPose, hit ) );
		}

		// Note: Along the floor up to the wall, without catching on the edges inside the floor
		RayHit hit;
		ASSERT_TRUE( CastShape( shape, resting, Vec3::V_Right, 10.0f, meshFloor, RigidTransform::V_Identity, hit ) );
		EXPECT_NEAR( hit.distance, 4.0f - 0.2f - shape.GetBounds( RigidTransform::V_Identity ).max.x, kTolerance );
		EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Left, kTolerance ) );
	}
}

TEST( ShapeQueriesTests, AMeshNeverMovesAndOnlyStopsFromItsFront )
{
	const ColliderShape floor = MakeFloorAndWall();
	RayHit              hit;
	EXPECT_FALSE( CastShape( floor, At( 0.0f, 5.0f, 0.0f ), Vec3::V_Down, 10.0f, MakeBox( Vec3::V_One ), RigidTransform::V_Identity, hit ) );
	for( const ColliderShape& shape : { MakeSphere( 0.5f ), MakeBox( Vec3( 0.5f, 0.5f, 0.5f ) ), MakeCapsule( 0.2f, 0.3f ) } )
	{
		ASSERT_TRUE( CastShape( shape, At( 0.2f, 3.0f, 0.1f ), Vec3::V_Down, 10.0f, floor, RigidTransform::V_Identity, hit ) );
		EXPECT_NEAR( hit.distance, 2.5f, kTolerance );
		EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Up, kTolerance ) );
		EXPECT_FALSE( CastShape( shape, At( 0.2f, -3.0f, 0.1f ), Vec3::V_Up, 10.0f, floor, RigidTransform::V_Identity, hit ) );

		// Note: Starts above it and goes past its border, so it is behind it by the time it gets there.
		EXPECT_FALSE( CastShape( shape, At( -7.0f, 1.0f, 0.1f ), Normalize( Vec3( 1.0f, -1.0f, 0.0f ) ), 20.0f, floor, RigidTransform::V_Identity, hit ) );
	}

	// Note: The same for a turned box and a tilted triangle, where neither the box's sides nor the tree tell them apart
	const Quat          tilt     = GetQuatFromEuler( Vec3( 25.0f, 10.0f, 35.0f ) );
	const ColliderShape triangle = MakeMesh( { tilt.Rotate( Vec3( -4.0f, 0.0f, -9.0f ) ), tilt.Rotate( Vec3( -4.0f, 0.0f, 9.0f ) ), tilt.Rotate( Vec3( 9.0f, 0.0f, 0.0f ) ) }, { 0, 1, 2 } );
	const ColliderShape box      = MakeBox( Vec3( 0.1f, 0.1f, 0.1f ) );
	const Vec3          above    = tilt.Rotate( Vec3( -7.0f, 0.2f, 0.1f ) );
	EXPECT_FALSE( CastShape( box, At( above.x, above.y, above.z ), tilt.Rotate( Normalize( Vec3( 1.0f, -0.16f, 0.0f ) ) ), 20.0f, triangle, RigidTransform::V_Identity, hit ) );
}

// Note: A bit inside the floor, the box meets the ramp's lowest edge face on, as if it were a wall
TEST( ShapeQueriesTests, ARampThatGoesOnFromTheFloorStopsWithItsOwnNormal )
{
	const ColliderShape floor = MakeMesh( { Vec3( -4.0f, 0.0f, -4.0f ), Vec3( -4.0f, 0.0f, 4.0f ), Vec3( 1.0f, 0.0f, 4.0f ), Vec3( 1.0f, 0.0f, -4.0f ), Vec3( 5.0f, 1.0f, 4.0f ), Vec3( 5.0f, 1.0f, -4.0f ) }, { 0, 1, 2, 0, 2, 3, 3, 2, 4, 3, 4, 5 } );
	const Vec3          ramp  = Normalize( Vec3( -1.0f, 4.0f, 0.0f ) );
	for( const ColliderShape& shape : { MakeSphere( 0.5f ), MakeBox( Vec3( 0.5f, 0.5f, 0.5f ) ), MakeCapsule( 0.3f, 0.2f ) } )
	{
		RayHit hit;
		ASSERT_TRUE( CastShape( shape, At( -2.0f, 0.495f, 0.1f ), Vec3::V_Right, 10.0f, floor, RigidTransform::V_Identity, hit ) );
		EXPECT_TRUE( IsClose( hit.normal, ramp, kTolerance ) ) << hit.normal.x << " " << hit.normal.y;
	}
}

// Note: Against moving in small steps, over every pair of types
TEST( ShapeQueriesTests, MatchesMovingUntilItTouches )
{
	constexpr float kLength = 6.0f;
	constexpr float kStep   = 0.05f;

	RandomShapes random;
	for( int i = 0; i < 9 * 300; ++i )
	{
		const ColliderShape  first      = random.MakeShape( static_cast<ColliderType>( i % 3 ) );
		const ColliderShape  second     = random.MakeShape( static_cast<ColliderType>( i / 3 % 3 ) );
		const RigidTransform firstPose  = random.MakePose( 4.0f );
		const RigidTransform secondPose = random.MakePose( 0.3f );
		const Vec3           direction  = random.MakeDirection( firstPose.position );
		if( ShapesTouch( first, firstPose, second, secondPose ) )
			continue;

		RayHit     hit;
		const bool bHit = CastShape( first, firstPose, direction, kLength, second, secondPose, hit );

		float touched = FLT_MAX;
		for( float distance = 0.0f; distance <= kLength && touched == FLT_MAX; distance += kStep )
		{
			touched = ShapesTouch( first, Move( firstPose, direction * Scalar( distance ) ), second, secondPose ) ? distance : FLT_MAX;
		}
		if( !bHit )
		{
			ASSERT_EQ( touched, FLT_MAX ) << "cast " << i;
			continue;
		}

		// Note: A short one that only grazes can fit between two steps
		ASSERT_LE( hit.distance, touched + kTolerance ) << "cast " << i;
		EXPECT_FALSE( ShapesTouch( first, Move( firstPose, direction * Scalar( hit.distance - 0.002f ) ), second, secondPose ) ) << "cast " << i;

		// Note: Both surfaces are there, so a tiny ball at the point touches both
		const ColliderShape  ball = MakeSphere( 0.003f );
		const RigidTransform place( hit.point, Quat::V_Identity );
		EXPECT_TRUE( ShapesTouch( ball, place, second, secondPose ) ) << "cast " << i;
		EXPECT_TRUE( ShapesTouch( ball, place, first, Move( firstPose, direction * Scalar( hit.distance ) ) ) ) << "cast " << i;
		EXPECT_NEAR( hit.normal.Length(), 1.0f, kTolerance );
		EXPECT_LT( hit.normal.Dot( direction ), 0.0f ) << "cast " << i;
	}
}

TEST( ShapeQueriesTests, ABoxsTrianglesStopTheSameAsTheBox )
{
	RandomShapes random;
	u32          hitCount = 0;
	for( int i = 0; i < 1500; ++i )
	{
		const Vec3           size      = random.MakeSizes();
		const ColliderShape  shape     = random.MakeShape( static_cast<ColliderType>( i % 3 ) );
		const ColliderShape  box       = MakeBox( size );
		const ColliderShape  mesh      = MakeBoxMesh( size );
		const RigidTransform pose      = random.MakePose( 4.0f );
		const RigidTransform otherPose = random.MakePose( 0.3f );
		const Vec3           direction = random.MakeDirection( pose.position );
		if( ShapesTouch( shape, pose, box, otherPose ) )
			continue;

		RayHit     boxHit;
		RayHit     meshHit;
		const bool bHit = CastShape( shape, pose, direction, 6.0f, box, otherPose, boxHit );
		ASSERT_EQ( CastShape( shape, pose, direction, 6.0f, mesh, otherPose, meshHit ), bHit ) << "cast " << i;

		RayHit     boxRayHit;
		RayHit     meshRayHit;
		const Ray  ray( pose.position, direction );
		const bool bRayHit = RaycastShape( ray, 6.0f, box, otherPose, boxRayHit );
		ASSERT_EQ( RaycastShape( ray, 6.0f, mesh, otherPose, meshRayHit ), bRayHit ) << "ray " << i;
		if( bRayHit )
		{
			ExpectHit( meshRayHit, boxRayHit.distance, boxRayHit.point, boxRayHit.normal );
		}

		if( bHit )
		{
			++hitCount;
			EXPECT_NEAR( meshHit.distance, boxHit.distance, kTolerance ) << "cast " << i;
			EXPECT_GT( meshHit.normal.Dot( boxHit.normal ), 0.99f ) << "cast " << i;
		}
	}
	EXPECT_GT( hitCount, 500u );
}
