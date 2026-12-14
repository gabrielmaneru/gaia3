#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/shapeQueries.h>
#include <physics/shapes/colliderShape.h>
#include <physics/shapes/collisionMesh.h>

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
}

TEST( ShapeQueriesTests, ARayHitsABoxsTrianglesAsTheBox )
{
	RandomShapes random;
	u32          hitCount = 0;
	for( int i = 0; i < 1500; ++i )
	{
		const Vec3           size  = random.MakeSizes();
		const ColliderShape  box   = MakeBox( size );
		const ColliderShape  mesh  = MakeBoxMesh( size );
		const RigidTransform start = random.MakePose( 4.0f );
		const RigidTransform pose  = random.MakePose( 0.3f );
		const Ray            ray( start.position, random.MakeDirection( start.position ) );

		// Note: From inside, only the box is hit
		if( ShapesTouch( MakeSphere( 0.01f ), start, box, pose ) )
			continue;

		RayHit     boxHit;
		RayHit     meshHit;
		const bool bHit = RaycastShape( ray, 6.0f, box, pose, boxHit );
		ASSERT_EQ( RaycastShape( ray, 6.0f, mesh, pose, meshHit ), bHit ) << "ray " << i;
		if( bHit )
		{
			++hitCount;
			ExpectHit( meshHit, boxHit.distance, boxHit.point, boxHit.normal );
		}
	}
	EXPECT_GT( hitCount, 300u );
}
