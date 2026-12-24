#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <math.h>
#include <random>
#include <vector>

namespace
{
constexpr float kTolerance = 1e-3f;

MeshCollider MakeBoxMesh( const Vec3& halfSize )
{
	std::vector<Vec3> positions;
	for( int i = 0; i < 8; ++i )
	{
		positions.push_back( halfSize * Vec3( i & 1 ? 1.0f : -1.0f, i & 2 ? 1.0f : -1.0f, i & 4 ? 1.0f : -1.0f ) );
	}
	return MeshCollider( new_shared<CollisionMesh>( positions, std::vector<u32>{ 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6 } ) );
}

// Note: A floor at height 0 made of squares of one unit, with a wall at its end that faces back along X
MeshCollider MakeFloorAndWall()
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
	return MeshCollider( new_shared<CollisionMesh>( positions, indices ) );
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

	// Note: From a position toward somewhere near the origin, so many rays hit and many miss
	Vec3 MakeDirection( const Vec3& from ) { return Normalize( MakeVector() * Scalar( 1.5f ) - from ); }

private:
	std::mt19937                          m_Random = std::mt19937( 5 );
	std::uniform_real_distribution<float> m_Unit   = std::uniform_real_distribution<float>( -1.0f, 1.0f );
};
} // namespace

TEST( ColliderRaycastTests, ARayStopsAtItsLengthAndAtTheFrontOfAMesh )
{
	const Ray ray( Vec3( 0.0f, 5.0f, 0.0f ), Vec3::V_Down );
	RayHit    hit;
	ASSERT_TRUE( BoxCollider( Vec3::V_One ).Raycast( ray, 4.0f, hit ) );
	ExpectHit( hit, 4.0f, Vec3::V_Up, Vec3::V_Up );
	EXPECT_FALSE( BoxCollider( Vec3::V_One ).Raycast( ray, 3.9f, hit ) );
	ASSERT_TRUE( CapsuleCollider( 0.5f, 1.0f ).Raycast( ray, 10.0f, hit ) );
	EXPECT_NEAR( hit.distance, 3.5f, kTolerance );

	const MeshCollider   floor = MakeFloorAndWall();
	const RigidTransform pose( Vec3( 0.0f, 2.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	ASSERT_TRUE( RaycastTransformed( floor, pose, Ray( Vec3( 0.3f, 5.0f, 0.2f ), Vec3::V_Down ), 10.0f, hit ) );
	ExpectHit( hit, 3.0f, Vec3( 0.3f, 2.0f, 0.2f ), Vec3::V_Up );
	EXPECT_FALSE( RaycastTransformed( floor, pose, Ray( Vec3( 0.3f, 5.0f, 0.2f ), Vec3::V_Down ), 2.9f, hit ) );
	EXPECT_FALSE( RaycastTransformed( floor, pose, Ray( Vec3( 0.3f, -5.0f, 0.2f ), Vec3::V_Up ), 10.0f, hit ) );
}

TEST( ColliderRaycastTests, ARayHitsABoxsTrianglesAsTheBox )
{
	RandomShapes random;
	u32          hitCount = 0;
	for( int i = 0; i < 1500; ++i )
	{
		const Vec3           size = random.MakeSizes();
		BoxCollider          box( size );
		MeshCollider         mesh  = MakeBoxMesh( size );
		const RigidTransform start = random.MakePose( 4.0f );
		const RigidTransform pose  = random.MakePose( 0.3f );
		const Ray            ray( start.position, random.MakeDirection( start.position ) );

		// Note: When the ray starts inside, it only hits the box
		if( AreTouching( SphereCollider( 0.01f ), start, box, pose ) )
			continue;

		RayHit     boxHit;
		RayHit     meshHit;
		const bool bHit = RaycastTransformed( box, pose, ray, 6.0f, boxHit );
		ASSERT_EQ( RaycastTransformed( mesh, pose, ray, 6.0f, meshHit ), bHit ) << "ray " << i;
		if( bHit )
		{
			++hitCount;
			ExpectHit( meshHit, boxHit.distance, boxHit.point, boxHit.normal );
		}
	}
	EXPECT_GT( hitCount, 300u );
}
