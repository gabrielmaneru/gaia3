#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/collider/hullCollider.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/collider/triangleCollider.h>
#include <core/physics/contacts/contactManifold.h>
#include <core/physics/rigidBody.h>
#include <core/physics/shapes/collisionHull.h>
#include <core/physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <cfloat>
#include <math.h>
#include <vector>

namespace
{
SupportPointInfo GetSupport( const Collider& collider, const Vec3& direction, const RigidTransform& pose = RigidTransform::V_Identity )
{
	SupportPointInfo support;
	GetTransformedSupportPoint( collider, pose, direction, support );
	return support;
}

bool IsInside( const Collider& collider, const Vec3& point )
{
	if( collider.GetType() == ColliderType::Box )
	{
		const Vec3 halfSize = static_cast<const BoxCollider&>( collider ).GetHalfSize();
		return fabsf( point.x ) <= halfSize.x && fabsf( point.y ) <= halfSize.y && fabsf( point.z ) <= halfSize.z;
	}

	if( collider.GetType() == ColliderType::Cylinder )
	{
		const Cylinder cylinder = static_cast<const CylinderCollider&>( collider ).GetCylinder();
		return fabsf( point.y ) <= cylinder.segment.b.y && point.x * point.x + point.z * point.z <= cylinder.radius * cylinder.radius;
	}

	const float halfHeight = collider.GetType() == ColliderType::Capsule ? static_cast<const CapsuleCollider&>( collider ).GetHalfHeight() : 0.0f;
	const float pastEnd    = fmaxf( fabsf( point.y ) - halfHeight, 0.0f );
	return point.x * point.x + pastEnd * pastEnd + point.z * point.z <= collider.GetRadius() * collider.GetRadius();
}

// Note: Cuts the collider in small cubes, and adds the mass of each one by its squared distance to each axis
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

	const Vec3 inertia  = collider.GetMassProperties().inertia * Scalar( kMass );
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
	ExpectInertia( CylinderCollider( 0.5f, 1.0f ), Vec3( 0.5f, 1.0f, 0.5f ) );
}

TEST( ColliderTests, TheirVolumesAreTheKnownOnes )
{
	constexpr float kSphere = 4.18879f;
	EXPECT_FLOAT_EQ( BoxCollider( Vec3( 0.5f, 1.0f, 2.0f ) ).GetMassProperties().volume, 8.0f );
	EXPECT_NEAR( SphereCollider( 1.0f ).GetMassProperties().volume, kSphere, 1e-4f );
	EXPECT_NEAR( CapsuleCollider( 1.0f, 2.0f ).GetMassProperties().volume, kSphere * 4.0f, 1e-4f );
	EXPECT_NEAR( CylinderCollider( 1.0f, 2.0f ).GetMassProperties().volume, kSphere * 3.0f, 1e-4f );
	EXPECT_NEAR( HullCollider( MakeBoxHull( Vec3( 0.5f, 1.0f, 2.0f ) ) ).GetMassProperties().volume, 8.0f, 1e-4f );
}

TEST( ColliderTests, ACapsuleWithoutHeightTurnsLikeASphere )
{
	const Vec3 capsule = CapsuleCollider( 0.7f, 0.0f ).GetMassProperties().inertia;
	const Vec3 sphere  = SphereCollider( 0.7f ).GetMassProperties().inertia;
	EXPECT_FLOAT_EQ( capsule.x, sphere.x );
	EXPECT_FLOAT_EQ( capsule.y, sphere.y );
	EXPECT_FLOAT_EQ( capsule.z, sphere.z );
}

TEST( ColliderTests, AMeshHasTheBoundsOfItsTriangles )
{
	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	MeshCollider         collider;

	// Note: An empty collider only has its position
	EXPECT_EQ( collider.GetBounds().Transformed( pose ).min, pose.position );
	EXPECT_EQ( collider.GetBounds().Transformed( pose ).max, pose.position );

	collider.SetMesh( new_shared<CollisionMesh>( std::vector<Vec3>{ Vec3::V_Zero, Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) }, std::vector<u32>{ 0, 1, 2 } ) );
	EXPECT_TRUE( IsClose( collider.GetBounds().Transformed( pose ).min, Vec3( 1.0f, 2.0f, 1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( collider.GetBounds().Transformed( pose ).max, Vec3( 1.0f, 3.0f, 3.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetSupport( collider, -Vec3::V_Back, pose ).point, Vec3( 1.0f, 2.0f, 1.0f ), 1e-5f ) );
}

TEST( ColliderTests, WithoutItsFileItIsOnlyAPlace )
{
	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), Quat::V_Identity );
	HullCollider         hull;
	MeshCollider         mesh;
	for( Collider* collider : { static_cast<Collider*>( &hull ), static_cast<Collider*>( &mesh ) } )
	{
		EXPECT_EQ( GetSupport( *collider, Vec3::V_Up, pose ).point, pose.position );
		EXPECT_EQ( collider->GetBounds().Transformed( pose ).min, collider->GetBounds().Transformed( pose ).max );
		EXPECT_GT( collider->GetMassProperties().inertia.x, 0.0f );

		RayHit hit;
		EXPECT_FALSE( RaycastTransformed( *collider, pose, Ray( Vec3( 1.0f, 5.0f, 3.0f ), Vec3::V_Down ), 10.0f, hit ) );
	}
}

// Note: The support point is on the rim of a cylinder, a corner of a box or hull, an end of a capsule or the center of a sphere
TEST( ColliderTests, ItsSupportPointIsTheFarthestOne )
{
	const RigidTransform pose( Vec3( 3.0f, -2.0f, 1.0f ), GetQuatFromEuler( Vec3( 25.0f, 70.0f, -40.0f ) ) );
	const Vec3           halfSize( 0.5f, 1.0f, 2.0f );
	SphereCollider       sphere( 0.4f );
	CapsuleCollider      capsule( 0.4f, 1.5f );
	CylinderCollider     cylinder( 0.4f, 1.5f );
	BoxCollider          box( halfSize );
	HullCollider         hull( MakeBoxHull( halfSize ) );

	for( int i = 0; i < 200; ++i )
	{
		const Vec3 direction = GetQuatFromEuler( Vec3( i * 37.0f, i * 53.0f, 0.0f ) ).Rotate( Vec3::V_Right );
		const Vec3 local     = pose.rotation.Inverse().Rotate( direction );
		const Vec3 positive  = Max( local, -local );
		const auto getReach  = [&]( const Collider& collider ) { return ( GetSupport( collider, direction, pose ).point - pose.position ).Dot( direction ); };
		EXPECT_NEAR( getReach( sphere ), 0.0f, 1e-5f );
		EXPECT_NEAR( getReach( capsule ), positive.y * 1.5f, 1e-4f );

		// Note: Straight at a cap, the support point is one of a few fixed points, so it can be a bit less far
		EXPECT_NEAR( getReach( cylinder ), positive.y * 1.5f + sqrtf( local.x * local.x + local.z * local.z ) * 0.4f, positive.y > 0.99f ? 1e-3f : 1e-4f );
		EXPECT_NEAR( getReach( box ), positive.Dot( halfSize ), 1e-4f );
		EXPECT_NEAR( getReach( hull ), positive.Dot( halfSize ), 1e-4f );
	}
}

// Note: The direction from the center to a corner has to give that corner
TEST( ColliderTests, TheFeatureOfABoxOrAHullIsItsCorner )
{
	const RigidTransform pose( Vec3( 3.0f, -2.0f, 1.0f ), GetQuatFromEuler( Vec3( 25.0f, 70.0f, -40.0f ) ) );
	const Vec3           halfSize( 0.5f, 1.0f, 2.0f );
	BoxCollider          box( halfSize );
	HullCollider         hull( MakeBoxHull( halfSize ) );

	Vec3 corners[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( -halfSize, halfSize, corners );
	for( u32 i = 0; i < BoxTopology::kVertexCount; ++i )
	{
		const SupportPointInfo onBox = GetSupport( box, pose.rotation.Rotate( corners[i] ), pose );
		EXPECT_EQ( onBox.feature, i );
		EXPECT_TRUE( IsClose( onBox.point, TransformPoint( pose, corners[i] ), 1e-5f ) );

		const Vec3             hullCorner = hull.GetHull()->GetHull().GetCorners()[i];
		const SupportPointInfo onHull     = GetSupport( hull, pose.rotation.Rotate( hullCorner ), pose );
		EXPECT_EQ( onHull.feature, i );
		EXPECT_TRUE( IsClose( onHull.point, TransformPoint( pose, hullCorner ), 1e-5f ) );
	}
}

TEST( ColliderTests, TheFeatureOfARoundOneIsItsEnd )
{
	const SphereCollider  sphere;
	const CapsuleCollider capsule;
	EXPECT_EQ( GetSupport( sphere, Vec3::V_Up ).feature, GetSupport( sphere, Vec3::V_Right ).feature );
	EXPECT_EQ( GetSupport( capsule, Vec3( 1.0f, -0.1f, 0.0f ) ).feature, 0u );
	EXPECT_EQ( GetSupport( capsule, Vec3( 1.0f, 0.1f, 0.0f ) ).feature, 1u );
}

TEST( ColliderTests, TheFeatureOfACylinderIsItsEndOrAPartOfARim )
{
	const CylinderCollider cylinder( 0.5f, 1.0f );
	EXPECT_EQ( GetSupport( cylinder, Vec3( 1.0f, -0.05f, 0.0f ) ).feature, 0u );
	EXPECT_EQ( GetSupport( cylinder, Vec3( 1.0f, 0.05f, 0.0f ) ).feature, 1u );
	EXPECT_EQ( GetSupport( cylinder, Vec3( 0.0f, 0.05f, 1.0f ) ).feature, 1u );

	// Note: Almost straight at a cap the support point doesn't change. Between that and the side, it follows the direction
	const SupportPointInfo straight = GetSupport( cylinder, Vec3( 0.03f, 1.0f, 0.002f ) );
	EXPECT_EQ( straight.point, GetSupport( cylinder, Vec3( 0.03f, 1.0f, 0.0f ) ).point );
	EXPECT_GE( straight.feature, 2u );
	EXPECT_NE( straight.feature, GetSupport( cylinder, Vec3( -0.03f, 1.0f, 0.0f ) ).feature );
	EXPECT_NE( straight.feature, GetSupport( cylinder, Vec3( 0.03f, -1.0f, 0.0f ) ).feature );

	const SupportPointInfo leaning = GetSupport( cylinder, Vec3( 1.0f, 1.0f, 0.1f ) );
	EXPECT_EQ( leaning.feature, straight.feature );
	EXPECT_TRUE( IsClose( leaning.point, Normalize( Vec3( 1.0f, 0.0f, 0.1f ) ) * Scalar( 0.5f ) + Vec3::V_Up, 1e-5f ) );
}

TEST( ColliderTests, TheFeatureOfAMeshSaysWhichTriangle )
{
	const std::vector<Vec3> positions = { Vec3::V_Zero, Vec3( 0.0f, 0.0f, 1.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 9.0f, 0.0f, 0.0f ), Vec3( 9.0f, 0.0f, 1.0f ), Vec3( 10.0f, 0.0f, 0.0f ) };
	const MeshCollider      mesh( new_shared<CollisionMesh>( positions, std::vector<u32>{ 0, 1, 2, 3, 4, 5 } ) );
	const SupportPointInfo  farthest = GetSupport( mesh, Vec3::V_Right );
	EXPECT_EQ( farthest.point, positions[5] );
	EXPECT_EQ( farthest.feature, TriangleCollider::MakeSurfaceFeature( 1, 2 ) );
	EXPECT_EQ( TriangleCollider::GetSurfaceTriangle( farthest.feature ), 1u );

	// Note: The feature of any part of a triangle has its index, and no two are the same
	const u32 whole = TriangleCollider::MakeSurfaceFeature( 70000, ContactFeature::kWhole );
	EXPECT_EQ( TriangleCollider::GetSurfaceTriangle( whole ), 70000u );
	for( u32 i = 0; i < 6; ++i )
	{
		EXPECT_EQ( TriangleCollider::GetSurfaceTriangle( TriangleCollider::MakeSurfaceFeature( 70000, i ) ), 70000u );
		EXPECT_NE( TriangleCollider::MakeSurfaceFeature( 70000, i ), whole );
	}
}

// Note: Every point of the shape is inside the bounds, and some point touches each side
TEST( ColliderTests, ItsBoundsFitItTurned )
{
	const RigidTransform pose( Vec3( 3.0f, -2.0f, 1.0f ), GetQuatFromEuler( Vec3( 25.0f, 70.0f, -40.0f ) ) );
	const Vec3           halfSize( 0.5f, 1.0f, 2.0f );
	SphereCollider       sphere( 0.4f );
	CapsuleCollider      capsule( 0.4f, 1.5f );
	CylinderCollider     cylinder( 0.4f, 1.5f );
	BoxCollider          box( halfSize );
	for( Collider* collider : { static_cast<Collider*>( &sphere ), static_cast<Collider*>( &box ), static_cast<Collider*>( &capsule ), static_cast<Collider*>( &cylinder ) } )
	{
		constexpr int kCount = 120;
		BoundingBox   points;
		BoundingBox   placedPoints;
		for( int i = 0; i <= kCount; ++i )
		{
			for( int j = 0; j <= kCount; ++j )
			{
				// Note: Goes over the faces of a box, or around a round shape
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
				else if( collider->GetType() == ColliderType::Cylinder )
				{
					point = Vec3( cosf( around ) * 0.4f, u < 0.5f ? 1.5f : -1.5f, sinf( around ) * 0.4f );
				}
				points.Add( point );
				placedPoints.Add( TransformPoint( pose, point ) );
			}
		}

		const BoundingBox bounds = collider->GetBounds();
		EXPECT_TRUE( IsClose( bounds.min, points.min, 2e-3f ) ) << static_cast<int>( collider->GetType() );
		EXPECT_TRUE( IsClose( bounds.max, points.max, 2e-3f ) ) << static_cast<int>( collider->GetType() );

		const BoundingBox placedBounds = GetTransformedBounds( *collider, pose );
		EXPECT_TRUE( IsClose( placedBounds.min, placedPoints.min, 2e-3f ) ) << static_cast<int>( collider->GetType() );
		EXPECT_TRUE( IsClose( placedBounds.max, placedPoints.max, 2e-3f ) ) << static_cast<int>( collider->GetType() );
	}
}

// Note: The corners are away from the pose, as a triangle can be turned around any point
TEST( ColliderTests, ATriangleIsWhereItsPoseSays )
{
	const RigidTransform   pose( Vec3( 3.0f, -2.0f, 1.0f ), GetQuatFromEuler( Vec3( 25.0f, 70.0f, -40.0f ) ) );
	const Triangle         triangle( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 2.0f ), Vec3( 3.0f, 0.5f, 0.0f ) );
	const Triangle         placed( TransformPoint( pose, triangle.a ), TransformPoint( pose, triangle.b ), TransformPoint( pose, triangle.c ) );
	const TriangleCollider collider( triangle );
	const TriangleCollider expected( placed );
	EXPECT_TRUE( IsClose( collider.GetTriangle().Transformed( pose ).b, placed.b, 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( pose, collider.GetCentroid() ), expected.GetCentroid(), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetTransformedBounds( collider, pose ).min, expected.GetBounds().min, 1e-5f ) );
	for( int i = 0; i < 50; ++i )
	{
		const Vec3             direction = GetQuatFromEuler( Vec3( i * 37.0f, i * 53.0f, 0.0f ) ).Rotate( Vec3::V_Right );
		const SupportPointInfo support   = GetSupport( collider, direction, pose );
		EXPECT_TRUE( IsClose( support.point, GetSupport( expected, direction ).point, 1e-5f ) );
		EXPECT_EQ( support.feature, GetSupport( expected, direction ).feature );
	}

	RayHit    hit;
	const Ray ray( expected.GetCentroid() + placed.GetNormal() * Scalar( 2.0f ), -placed.GetNormal() );
	ASSERT_TRUE( RaycastTransformed( collider, pose, ray, 3.0f, hit ) );
	EXPECT_NEAR( hit.distance, 2.0f, 1e-5f );
}

TEST( ColliderTests, AMeshGivesItsTrianglesInsideTheBounds )
{
	const std::vector<Vec3> positions = { Vec3::V_Zero, Vec3( 0.0f, 0.0f, 1.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 1.0f ), Vec3( 9.0f, 0.0f, 0.0f ), Vec3( 9.0f, 0.0f, 1.0f ), Vec3( 10.0f, 0.0f, 0.0f ) };
	MeshCollider            mesh( new_shared<CollisionMesh>( positions, std::vector<u32>{ 0, 1, 2, 2, 1, 3, 4, 5, 6 } ) );

	// Note: The far triangle is out of the bounds
	const Vec3                   center( 0.5f, 0.0f, 0.5f );
	const Vec3                   reach( 0.4f, 0.4f, 0.4f );
	std::vector<SurfaceTriangle> triangles;
	mesh.AddTriangles( BoundingBox{ center - reach, center + reach }, triangles );
	ASSERT_EQ( triangles.size(), 2u );
	for( u32 i = 0; i < 2; ++i )
	{
		EXPECT_EQ( triangles[i].number, i );
		EXPECT_TRUE( IsClose( triangles[i].triangle.GetNormal(), Vec3::V_Up, 1e-5f ) );
	}
	EXPECT_TRUE( triangles[0].triangle.c == positions[2] );
	EXPECT_EQ( triangles[0].edges[0], SurfaceEdge::Convex );
	EXPECT_EQ( triangles[0].edges[1], SurfaceEdge::Flat );

	triangles.clear();
	MeshCollider().AddTriangles( BoundingBox{ center - reach, center + reach }, triangles );
	BoxCollider().AddTriangles( BoundingBox{ center - reach, center + reach }, triangles );
	EXPECT_TRUE( triangles.empty() );
}
