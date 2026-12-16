#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/topology/box.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/meshCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/collider/triangleCollider.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <cfloat>
#include <math.h>
#include <vector>

namespace
{
bool IsInside( const Collider& collider, const Vec3& point )
{
	if( collider.GetType() == ColliderType::Box )
	{
		const Vec3 halfSize = static_cast<const BoxCollider&>( collider ).GetHalfSize();
		return fabsf( point.x ) <= halfSize.x && fabsf( point.y ) <= halfSize.y && fabsf( point.z ) <= halfSize.z;
	}

	const float halfHeight = collider.GetType() == ColliderType::Capsule ? static_cast<const CapsuleCollider&>( collider ).GetHalfHeight() : 0.0f;
	const float pastEnd    = fmaxf( fabsf( point.y ) - halfHeight, 0.0f );
	return point.x * point.x + pastEnd * pastEnd + point.z * point.z <= collider.GetRadius() * collider.GetRadius();
}

// Note: Adds up the mass of small cubes by their squared distance to each axis
Vec3 SumInertia( const Collider& collider, float mass, const Vec3& reach )
{
	constexpr int kCount = 80;

	double x     = 0.0;
	double y     = 0.0;
	double z     = 0.0;
	u64    count = 0;
	for( int i = 0; i < kCount * kCount * kCount; ++i )
	{
		auto getOffset = []( int index ) { return ( static_cast<float>( index ) + 0.5f ) / kCount * 2.0f - 1.0f; };

		const Vec3 point = reach * Vec3( getOffset( i % kCount ), getOffset( i / kCount % kCount ), getOffset( i / kCount / kCount ) );
		if( !IsInside( collider, point ) )
			continue;

		x += point.y * point.y + point.z * point.z;
		y += point.x * point.x + point.z * point.z;
		z += point.x * point.x + point.y * point.y;
		++count;
	}

	const double cubeMass = mass / static_cast<double>( count );
	return Vec3( static_cast<float>( x * cubeMass ), static_cast<float>( y * cubeMass ), static_cast<float>( z * cubeMass ) );
}

void ExpectInertia( const Collider& collider, const Vec3& reach )
{
	constexpr float kMass = 3.0f;

	const Vec3 inertia  = collider.GetInertia( kMass );
	const Vec3 expected = SumInertia( collider, kMass, reach );
	EXPECT_NEAR( inertia.x, expected.x, expected.x * 0.01f );
	EXPECT_NEAR( inertia.y, expected.y, expected.y * 0.01f );
	EXPECT_NEAR( inertia.z, expected.z, expected.z * 0.01f );
}
shared<CollisionHull> MakeBoxHull( const Vec3& halfSize )
{
	std::vector<Vec3> corners( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( -halfSize, halfSize, corners.data() );
	return new_shared<CollisionHull>( ConvexHull( corners ) );
}
} // namespace

TEST( ColliderTests, InertiaMatchesAddingUpSmallCubes )
{
	ExpectInertia( BoxCollider( Vec3( 0.5f, 1.0f, 2.0f ) ), Vec3( 0.5f, 1.0f, 2.0f ) );
	ExpectInertia( SphereCollider( 1.5f ), Vec3( 1.5f, 1.5f, 1.5f ) );
	ExpectInertia( CapsuleCollider( 0.5f, 1.0f ), Vec3( 0.5f, 1.5f, 0.5f ) );
}

TEST( ColliderTests, ACapsuleWithoutHeightTurnsLikeASphere )
{
	const Vec3 capsule = CapsuleCollider( 0.7f, 0.0f ).GetInertia( 2.0f );
	const Vec3 sphere  = SphereCollider( 0.7f ).GetInertia( 2.0f );
	EXPECT_FLOAT_EQ( capsule.x, sphere.x );
	EXPECT_FLOAT_EQ( capsule.y, sphere.y );
	EXPECT_FLOAT_EQ( capsule.z, sphere.z );
}

TEST( ColliderTests, AMeshHasTheBoundsOfItsTriangles )
{
	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	MeshCollider         collider;
	collider.SetPose( pose );

	// Note: Only a place without one
	EXPECT_EQ( collider.GetBounds().min, pose.position );
	EXPECT_EQ( collider.GetBounds().max, pose.position );

	collider.SetMesh( new_shared<CollisionMesh>( std::vector<Vec3>{ Vec3::V_Zero, Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) }, std::vector<u32>{ 0, 1, 2 } ) );
	EXPECT_TRUE( IsClose( collider.GetBounds().min, Vec3( 1.0f, 2.0f, 1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( collider.GetBounds().max, Vec3( 1.0f, 3.0f, 3.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( collider.GetSupportPoint( -Vec3::V_Back ), Vec3( 1.0f, 2.0f, 1.0f ), 1e-5f ) );
}

TEST( ColliderTests, WithoutItsFileItIsOnlyAPlace )
{
	HullCollider hull;
	MeshCollider mesh;
	for( Collider* collider : { static_cast<Collider*>( &hull ), static_cast<Collider*>( &mesh ) } )
	{
		collider->SetPose( RigidTransform( Vec3( 1.0f, 2.0f, 3.0f ), Quat::V_Identity ) );
		EXPECT_EQ( collider->GetSupportPoint( Vec3::V_Up ), Vec3( 1.0f, 2.0f, 3.0f ) );
		EXPECT_EQ( collider->GetBounds().min, collider->GetBounds().max );
		EXPECT_GT( collider->GetInertia( 1.0f ).x, 0.0f );

		RayHit hit;
		EXPECT_FALSE( collider->Raycast( Ray( Vec3( 1.0f, 5.0f, 3.0f ), Vec3::V_Down ), 10.0f, hit ) );
	}
}

// Note: The farthest of a box's corners, a capsule's ends, a sphere's center and a hull's corners
TEST( ColliderTests, ItsSupportPointIsTheFarthestOne )
{
	const RigidTransform pose( Vec3( 3.0f, -2.0f, 1.0f ), GetQuatFromEuler( Vec3( 25.0f, 70.0f, -40.0f ) ) );
	const Vec3           halfSize( 0.5f, 1.0f, 2.0f );
	SphereCollider       sphere( 0.4f );
	CapsuleCollider      capsule( 0.4f, 1.5f );
	BoxCollider          box( halfSize );
	HullCollider         hull( MakeBoxHull( halfSize ) );
	sphere.SetPose( pose );
	capsule.SetPose( pose );
	box.SetPose( pose );
	hull.SetPose( RigidTransform( pose.position, pose.rotation * hull.GetHull()->GetMass().axes ) );

	for( int i = 0; i < 200; ++i )
	{
		const Vec3 direction = GetQuatFromEuler( Vec3( i * 37.0f, i * 53.0f, 0.0f ) ).Rotate( Vec3::V_Right );
		const Vec3 local     = pose.rotation.Inverse().Rotate( direction );
		const Vec3 positive  = Max( local, -local );
		const auto getReach  = [&]( const Collider& collider ) { return ( collider.GetSupportPoint( direction ) - pose.position ).Dot( direction ); };
		EXPECT_NEAR( getReach( sphere ), 0.0f, 1e-5f );
		EXPECT_NEAR( getReach( capsule ), positive.y * 1.5f, 1e-4f );
		EXPECT_NEAR( getReach( box ), positive.Dot( halfSize ), 1e-4f );
		EXPECT_NEAR( getReach( hull ), positive.Dot( halfSize ), 1e-4f );
	}
}

// Note: Every point of the shape is inside, and some reach each side
TEST( ColliderTests, ItsBoundsFitItTurned )
{
	const RigidTransform pose( Vec3( 3.0f, -2.0f, 1.0f ), GetQuatFromEuler( Vec3( 25.0f, 70.0f, -40.0f ) ) );
	const Vec3           halfSize( 0.5f, 1.0f, 2.0f );
	SphereCollider       sphere( 0.4f );
	CapsuleCollider      capsule( 0.4f, 1.5f );
	BoxCollider          box( halfSize );
	for( Collider* collider : { static_cast<Collider*>( &sphere ), static_cast<Collider*>( &box ), static_cast<Collider*>( &capsule ) } )
	{
		collider->SetPose( pose );

		constexpr int kCount = 120;
		BoundingBox   points;
		for( int i = 0; i <= kCount; ++i )
		{
			for( int j = 0; j <= kCount; ++j )
			{
				// Note: Over the faces of a box, or around a round shape
				const float u         = static_cast<float>( i ) / kCount;
				const float v         = static_cast<float>( j ) / kCount;
				const float up        = ToRadians( u * 180.0f );
				const float around    = ToRadians( v * 360.0f );
				const Vec3  direction = Vec3( sinf( up ) * cosf( around ), cosf( up ), sinf( up ) * sinf( around ) );
				Vec3        point     = direction * Scalar( collider->GetRadius() );
				if( collider->GetType() == ColliderType::Box )
				{
					const float side = j % 2 == 0 ? 1.0f : -1.0f;
					point            = Vec3( side, u < 0.5f ? 1.0f : -1.0f, v < 0.5f ? 1.0f : -1.0f ) * halfSize;
				}
				else if( collider->GetType() == ColliderType::Capsule )
				{
					point.y += direction.y >= 0.0f ? capsule.GetHalfHeight() : -capsule.GetHalfHeight();
				}
				points.Add( pose.position + pose.rotation.Rotate( point ) );
			}
		}

		const BoundingBox bounds = collider->GetBounds();
		EXPECT_TRUE( IsClose( bounds.min, points.min, 2e-3f ) ) << static_cast<int>( collider->GetType() );
		EXPECT_TRUE( IsClose( bounds.max, points.max, 2e-3f ) ) << static_cast<int>( collider->GetType() );
	}
}

// Note: Only those with flat faces have one, the same for a box and a hull of its corners
TEST( ColliderTests, ItsFaceIsTheOneThatLooksThatWay )
{
	const RigidTransform pose( Vec3( 3.0f, -2.0f, 1.0f ), GetQuatFromEuler( Vec3( 25.0f, 70.0f, -40.0f ) ) );
	const Vec3           halfSize( 0.5f, 1.0f, 2.0f );
	BoxCollider          box( halfSize );
	HullCollider         hull( MakeBoxHull( halfSize ) );
	box.SetPose( pose );
	hull.SetPose( RigidTransform( pose.position, pose.rotation * hull.GetHull()->GetMass().axes ) );
	for( const Collider* collider : { static_cast<Collider*>( &box ), static_cast<Collider*>( &hull ) } )
	{
		SCOPED_TRACE( static_cast<int>( collider->GetType() ) );
		ShapeFace face;
		ASSERT_TRUE( collider->GetFaceToward( pose.rotation.Rotate( Vec3( 0.2f, 0.9f, -0.1f ) ), face ) );
		EXPECT_TRUE( IsClose( face.normal, pose.rotation.Rotate( Vec3::V_Up ), 1e-4f ) );
		ASSERT_EQ( face.corners.size(), 4u );
		for( const Vec3& corner : face.corners )
		{
			EXPECT_NEAR( ( corner - pose.position ).Dot( face.normal ), halfSize.y, 1e-4f );
		}
	}

	ShapeFace face;
	EXPECT_FALSE( SphereCollider().GetFaceToward( Vec3::V_Up, face ) );
	EXPECT_FALSE( CapsuleCollider().GetFaceToward( Vec3::V_Up, face ) );
	EXPECT_FALSE( MeshCollider().GetFaceToward( Vec3::V_Up, face ) );

	// Note: A triangle has no back
	const Triangle triangle( Vec3::V_Zero, Vec3( 0.0f, 0.0f, 1.0f ), Vec3( 1.0f, 0.0f, 0.0f ) );
	ASSERT_TRUE( TriangleCollider( triangle ).GetFaceToward( Vec3::V_Down, face ) );
	EXPECT_EQ( face.normal, triangle.GetNormal() );
}

TEST( ColliderTests, AMeshGivesItsTrianglesInTheWorld )
{
	const std::vector<Vec3> positions = { Vec3::V_Zero, Vec3( 0.0f, 0.0f, 1.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 1.0f ), Vec3( 9.0f, 0.0f, 0.0f ), Vec3( 9.0f, 0.0f, 1.0f ), Vec3( 10.0f, 0.0f, 0.0f ) };
	const RigidTransform    pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	MeshCollider            mesh( new_shared<CollisionMesh>( positions, std::vector<u32>{ 0, 1, 2, 2, 1, 3, 4, 5, 6 } ) );
	mesh.SetPose( pose );

	// Note: The far one is out of the bounds
	const Vec3                   center = TransformPoint( pose, Vec3( 0.5f, 0.0f, 0.5f ) );
	const Vec3                   reach( 0.4f, 0.4f, 0.4f );
	std::vector<SurfaceTriangle> triangles;
	mesh.AddTriangles( BoundingBox{ center - reach, center + reach }, triangles );
	ASSERT_EQ( triangles.size(), 2u );
	for( u32 i = 0; i < 2; ++i )
	{
		EXPECT_EQ( triangles[i].number, i );
		EXPECT_TRUE( IsClose( triangles[i].triangle.GetNormal(), Vec3::V_Up, 1e-5f ) );
	}
	EXPECT_TRUE( IsClose( triangles[0].triangle.c, TransformPoint( pose, positions[2] ), 1e-5f ) );
	EXPECT_EQ( triangles[0].edges[0], SurfaceEdge::Convex );
	EXPECT_EQ( triangles[0].edges[1], SurfaceEdge::Flat );

	triangles.clear();
	MeshCollider().AddTriangles( BoundingBox{ center - reach, center + reach }, triangles );
	BoxCollider().AddTriangles( BoundingBox{ center - reach, center + reach }, triangles );
	EXPECT_TRUE( triangles.empty() );
}
