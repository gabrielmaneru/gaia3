#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <physics/shapes/colliderShape.h>
#include <physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <math.h>

namespace
{
bool IsInside( const ColliderShape& shape, const Vec3& point )
{
	if( shape.type == ColliderType::Box )
		return fabsf( point.x ) <= shape.halfSize.x && fabsf( point.y ) <= shape.halfSize.y && fabsf( point.z ) <= shape.halfSize.z;

	const float halfHeight = shape.type == ColliderType::Capsule ? shape.halfHeight : 0.0f;
	const float pastEnd    = fmaxf( fabsf( point.y ) - halfHeight, 0.0f );
	return point.x * point.x + pastEnd * pastEnd + point.z * point.z <= shape.radius * shape.radius;
}

// Note: Adds up the mass of small cubes by their squared distance to each axis
Vec3 SumInertia( const ColliderShape& shape, float mass, const Vec3& reach )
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
		if( !IsInside( shape, point ) )
			continue;

		x += point.y * point.y + point.z * point.z;
		y += point.x * point.x + point.z * point.z;
		z += point.x * point.x + point.y * point.y;
		++count;
	}

	const double cubeMass = mass / static_cast<double>( count );
	return Vec3( static_cast<float>( x * cubeMass ), static_cast<float>( y * cubeMass ), static_cast<float>( z * cubeMass ) );
}

void ExpectInertia( const ColliderShape& shape, const Vec3& reach )
{
	constexpr float kMass = 3.0f;

	const Vec3 inertia  = shape.GetInertia( kMass );
	const Vec3 expected = SumInertia( shape, kMass, reach );
	EXPECT_NEAR( inertia.x, expected.x, expected.x * 0.01f );
	EXPECT_NEAR( inertia.y, expected.y, expected.y * 0.01f );
	EXPECT_NEAR( inertia.z, expected.z, expected.z * 0.01f );
}
} // namespace

TEST( ColliderShapeTests, InertiaMatchesAddingUpSmallCubes )
{
	ColliderShape box;
	box.halfSize = Vec3( 0.5f, 1.0f, 2.0f );
	ExpectInertia( box, box.halfSize );

	ColliderShape sphere;
	sphere.type   = ColliderType::Sphere;
	sphere.radius = 1.5f;
	ExpectInertia( sphere, Vec3( 1.5f, 1.5f, 1.5f ) );

	ColliderShape capsule;
	capsule.type       = ColliderType::Capsule;
	capsule.radius     = 0.5f;
	capsule.halfHeight = 1.0f;
	ExpectInertia( capsule, Vec3( 0.5f, 1.5f, 0.5f ) );
}

TEST( ColliderShapeTests, ACapsuleWithoutHeightTurnsLikeASphere )
{
	ColliderShape shape;
	shape.radius     = 0.7f;
	shape.halfHeight = 0.0f;

	shape.type         = ColliderType::Capsule;
	const Vec3 capsule = shape.GetInertia( 2.0f );
	shape.type         = ColliderType::Sphere;
	const Vec3 sphere  = shape.GetInertia( 2.0f );

	EXPECT_FLOAT_EQ( capsule.x, sphere.x );
	EXPECT_FLOAT_EQ( capsule.y, sphere.y );
	EXPECT_FLOAT_EQ( capsule.z, sphere.z );
}

TEST( ColliderShapeTests, AMeshHasTheBoundsOfItsTriangles )
{
	ColliderShape shape;
	shape.type = ColliderType::Mesh;
	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );

	// Note: Only a place without one
	EXPECT_EQ( shape.GetBounds( pose ).min, pose.position );
	EXPECT_EQ( shape.GetBounds( pose ).max, pose.position );

	shape.mesh = new_shared<CollisionMesh>( std::vector<Vec3>{ Vec3::V_Zero, Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) }, std::vector<u32>{ 0, 1, 2 } );
	EXPECT_TRUE( IsClose( shape.GetBounds( pose ).min, Vec3( 1.0f, 2.0f, 1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( shape.GetBounds( pose ).max, Vec3( 1.0f, 3.0f, 3.0f ), 1e-5f ) );
}

// Note: Every point of the shape is inside, and some reach each side
TEST( ColliderShapeTests, ItsBoundsFitItTurned )
{
	ColliderShape shape;
	shape.halfSize   = Vec3( 0.5f, 1.0f, 2.0f );
	shape.radius     = 0.4f;
	shape.halfHeight = 1.5f;

	const RigidTransform pose( Vec3( 3.0f, -2.0f, 1.0f ), GetQuatFromEuler( Vec3( 25.0f, 70.0f, -40.0f ) ) );
	for( const ColliderType type : { ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule } )
	{
		shape.type = type;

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
				Vec3        point     = direction * Scalar( shape.radius );
				if( type == ColliderType::Box )
				{
					const float side = j % 2 == 0 ? 1.0f : -1.0f;
					point            = Vec3( side, u < 0.5f ? 1.0f : -1.0f, v < 0.5f ? 1.0f : -1.0f ) * shape.halfSize;
				}
				else if( type == ColliderType::Capsule )
				{
					point.y += direction.y >= 0.0f ? shape.halfHeight : -shape.halfHeight;
				}
				points.Add( pose.position + pose.rotation.Rotate( point ) );
			}
		}

		const BoundingBox bounds = shape.GetBounds( pose );
		EXPECT_TRUE( IsClose( bounds.min, points.min, 2e-3f ) ) << static_cast<int>( type );
		EXPECT_TRUE( IsClose( bounds.max, points.max, 2e-3f ) ) << static_cast<int>( type );
	}
}
