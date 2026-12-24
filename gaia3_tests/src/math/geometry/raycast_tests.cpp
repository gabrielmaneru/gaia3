#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/geometry/closestPoint.h>
#include <core/math/geometry/raycast.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/objFile.h>

#include <cfloat>
#include <math.h>

namespace
{
Vec3 GetClosestPoint( const Cylinder& cylinder, const Vec3& point )
{
	const Segment& segment = cylinder.segment;
	const Vec3     along   = Normalize( segment.b - segment.a );
	const float    height  = ( point - segment.a ).Dot( along );
	const Vec3     outward = point - segment.a - along * Scalar( height );
	const float    across  = outward.Length();
	return segment.a + along * Scalar( Clamp( height, 0.0f, segment.GetLength() ) ) + outward * Scalar( across > cylinder.radius ? cylinder.radius / across : 1.0f );
}

// Note: A value from -1 to 1, which is always the same for the same i
float GetSample( int i )
{
	return sinf( static_cast<float>( i ) * 12.9898f + 78.233f );
}

Vec3 GetSampleVector( int i )
{
	return Vec3( GetSample( i ), GetSample( i + 1 ), GetSample( i + 2 ) );
}

// Note: Follows the ray with small steps and measures the distance to the shape. A ray that misses should never touch it. A ray that hits
// should come very close to it, as it can cross a corner between two steps, and the hit should be where it enters
template <typename Shape>
void ExpectHitsWhereTheRayEnters( const Shape& shape )
{
	int hits   = 0;
	int misses = 0;
	for( int i = 0; i < 200; ++i )
	{
		// Note: The rays start around the shape and go to points within 2 units of the origin, so some miss
		const Vec3 origin = GetSampleVector( i * 10 ) * Scalar( 4.0f );
		const Ray  ray( origin, GetSampleVector( i * 10 + 5 ) * Scalar( 2.0f ) - origin );

		float nearestSq = FLT_MAX;
		for( int step = 0; step <= 4000; ++step )
		{
			const Vec3 point = ray.GetPoint( static_cast<float>( step ) * 0.003f );
			nearestSq        = Min( nearestSq, point.DistanceSq( GetClosestPoint( shape, point ) ) );
		}

		RayHit hit;
		if( !Raycast( ray, shape, hit ) )
		{
			EXPECT_GT( nearestSq, 0.0f ) << i;
			++misses;
			continue;
		}
		EXPECT_LT( nearestSq, 1e-4f ) << i;

		++hits;
		EXPECT_TRUE( IsClose( hit.point, ray.GetPoint( hit.distance ), 1e-4f ) ) << i;
		EXPECT_NEAR( hit.normal.Length(), 1.0f, 1e-4f ) << i;
		if( hit.distance > 0.0f )
		{
			// Note: The hit is on the surface, the ray is outside just before it, and the normal faces the ray
			EXPECT_TRUE( IsClose( GetClosestPoint( shape, hit.point ), hit.point, 1e-4f ) ) << i;
			const Vec3 before = ray.GetPoint( hit.distance - 0.01f );
			EXPECT_GT( before.DistanceSq( GetClosestPoint( shape, before ) ), 0.0f ) << i;
			EXPECT_LE( hit.normal.Dot( ray.direction ), 0.0f ) << i;
		}
	}
	EXPECT_GT( hits, 40 );
	EXPECT_GT( misses, 20 );
}
} // namespace

TEST( RaycastTests, APlaneIsHitFromEitherSide )
{
	const Plane plane( Vec3::V_Up, 1.0f );
	RayHit      hit;
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.0f, 3.0f, 0.0f ), Vec3::V_Down ), plane, hit ) );
	EXPECT_NEAR( hit.distance, 2.0f, 1e-6f );
	EXPECT_TRUE( IsClose( hit.point, Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Up, 1e-6f ) );

	ASSERT_TRUE( Raycast( Ray( Vec3( 2.0f, -1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 1.0f ) ), plane, hit ) );
	EXPECT_NEAR( hit.distance, 2.0f * sqrtf( 2.0f ), 1e-5f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Down, 1e-6f ) );

	EXPECT_FALSE( Raycast( Ray( Vec3( 0.0f, 3.0f, 0.0f ), Vec3::V_Up ), plane, hit ) );
	EXPECT_FALSE( Raycast( Ray( Vec3( 0.0f, 3.0f, 0.0f ), Vec3::V_Right ), plane, hit ) );

	// Note: The ray starts on the plane
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.0f, 1.0f, 0.0f ), Vec3::V_Down ), plane, hit ) );
	EXPECT_EQ( hit.distance, 0.0f );
}

TEST( RaycastTests, ASphereIsHitWhereTheRayEnters )
{
	const Sphere sphere( Vec3( 0.0f, 0.0f, -5.0f ), 1.0f );
	RayHit       hit;
	ASSERT_TRUE( Raycast( Ray( Vec3::V_Zero, Vec3::V_Front ), sphere, hit ) );
	EXPECT_NEAR( hit.distance, 4.0f, 1e-5f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Back, 1e-5f ) );

	// Note: A ray that only touches the sphere, one that goes away from it, and one that passes next to it
	EXPECT_TRUE( Raycast( Ray( Vec3( 1.0f, 0.0f, 0.0f ), Vec3::V_Front ), sphere, hit ) );
	EXPECT_NEAR( hit.distance, 5.0f, 1e-3f );
	EXPECT_FALSE( Raycast( Ray( Vec3::V_Zero, Vec3::V_Back ), sphere, hit ) );
	EXPECT_FALSE( Raycast( Ray( Vec3( 1.01f, 0.0f, 0.0f ), Vec3::V_Front ), sphere, hit ) );

	ASSERT_TRUE( Raycast( Ray( Vec3( 0.0f, 0.5f, -5.0f ), Vec3::V_Right ), sphere, hit ) );
	EXPECT_EQ( hit.distance, 0.0f );
	EXPECT_TRUE( IsClose( hit.point, Vec3( 0.0f, 0.5f, -5.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Left, 1e-6f ) );

	ExpectHitsWhereTheRayEnters( Sphere( Vec3( 0.2f, -0.1f, 0.3f ), 1.2f ) );
}

TEST( RaycastTests, ABoxIsHitOnTheFaceTheRayEnters )
{
	const AxisAlignedBox box( Vec3::V_Zero, Vec3( 1.0f, 2.0f, 3.0f ) );
	RayHit               hit;
	ASSERT_TRUE( Raycast( Ray( Vec3( 5.0f, 0.5f, 0.5f ), Vec3::V_Left ), box, hit ) );
	EXPECT_NEAR( hit.distance, 4.0f, 1e-6f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Right, 1e-6f ) );

	ASSERT_TRUE( Raycast( Ray( Vec3( 0.0f, -6.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.1f ) ), box, hit ) );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Down, 1e-6f ) );

	// Note: A ray along a face, one just outside of that face, one that goes away, and one from inside
	EXPECT_TRUE( Raycast( Ray( Vec3( 1.0f, 5.0f, 0.0f ), Vec3::V_Down ), box, hit ) );
	EXPECT_FALSE( Raycast( Ray( Vec3( 1.01f, 5.0f, 0.0f ), Vec3::V_Down ), box, hit ) );
	EXPECT_FALSE( Raycast( Ray( Vec3( 5.0f, 0.0f, 0.0f ), Vec3::V_Right ), box, hit ) );
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.5f, 0.0f, 0.0f ), Vec3::V_Right ), box, hit ) );
	EXPECT_EQ( hit.distance, 0.0f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Left, 1e-6f ) );

	ExpectHitsWhereTheRayEnters( AxisAlignedBox( Vec3( 0.2f, -0.1f, 0.3f ), Vec3( 1.2f, 0.6f, 0.9f ) ) );
}

TEST( RaycastTests, AnOrientedBoxIsHitLikeTheTurnedRayHitsItsBox )
{
	const OrientedBox box( Vec3( 1.0f, 2.0f, 3.0f ), GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 20.0f, 50.0f, -30.0f ) ) ), Vec3( 1.0f, 0.5f, 0.8f ) );
	const Ray         ray( Vec3( 6.0f, 4.0f, 1.0f ), box.center - Vec3( 6.0f, 4.0f, 1.0f ) );

	// Note: The same ray in the space of the box, against the box at the origin
	const Matrix33 toBox = Transpose( box.axes );
	RayHit         hit;
	RayHit         local;
	ASSERT_TRUE( Raycast( ray, box, hit ) );
	ASSERT_TRUE( Raycast( Ray( toBox * ( ray.origin - box.center ), toBox * ray.direction ), AxisAlignedBox( Vec3::V_Zero, box.halfSize ), local ) );
	EXPECT_NEAR( hit.distance, local.distance, 1e-5f );
	EXPECT_TRUE( IsClose( hit.normal, box.axes * local.normal, 1e-5f ) );

	ExpectHitsWhereTheRayEnters( OrientedBox( Vec3( 0.2f, -0.1f, 0.3f ), box.axes, Vec3( 1.2f, 0.6f, 0.9f ) ) );
}

TEST( RaycastTests, ACapsuleIsHitOnItsSideOrItsEnds )
{
	const Capsule capsule( Segment( Vec3( 0.0f, -1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) ), 0.5f );
	RayHit        hit;

	ASSERT_TRUE( Raycast( Ray( Vec3( 5.0f, 0.5f, 0.0f ), Vec3::V_Left ), capsule, hit ) );
	EXPECT_NEAR( hit.distance, 4.5f, 1e-5f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Right, 1e-5f ) );

	// Note: Down its axis, the ray hits the sphere of the top end first
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.0f, 5.0f, 0.0f ), Vec3::V_Down ), capsule, hit ) );
	EXPECT_NEAR( hit.distance, 3.5f, 1e-5f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Up, 1e-5f ) );

	ASSERT_TRUE( Raycast( Ray( Vec3( 5.0f, 1.3f, 0.0f ), Vec3::V_Left ), capsule, hit ) );
	EXPECT_NEAR( hit.point.y, 1.3f, 1e-5f );
	EXPECT_NEAR( hit.point.x, 0.4f, 1e-4f );

	EXPECT_FALSE( Raycast( Ray( Vec3( 5.0f, 1.6f, 0.0f ), Vec3::V_Left ), capsule, hit ) );
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.2f, 0.0f, 0.0f ), Vec3::V_Up ), capsule, hit ) );
	EXPECT_EQ( hit.distance, 0.0f );

	// Note: With both ends at the same place, it is a sphere
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.0f, 0.0f, 5.0f ), Vec3::V_Front ), Capsule( Segment( Vec3::V_Zero, Vec3::V_Zero ), 1.0f ), hit ) );
	EXPECT_NEAR( hit.distance, 4.0f, 1e-5f );

	ExpectHitsWhereTheRayEnters( Capsule( Segment( Vec3( -0.8f, -0.4f, 0.2f ), Vec3( 0.6f, 0.9f, -0.3f ) ), 0.6f ) );
}

TEST( RaycastTests, ACylinderIsHitOnItsSideOrItsCaps )
{
	const Cylinder cylinder( Segment( Vec3( 0.0f, -1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) ), 0.5f );
	RayHit         hit;

	ASSERT_TRUE( Raycast( Ray( Vec3( 5.0f, 0.9f, 0.0f ), Vec3::V_Left ), cylinder, hit ) );
	EXPECT_NEAR( hit.distance, 4.5f, 1e-5f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Right, 1e-5f ) );
	EXPECT_FALSE( Raycast( Ray( Vec3( 5.0f, 1.1f, 0.0f ), Vec3::V_Left ), cylinder, hit ) );

	ASSERT_TRUE( Raycast( Ray( Vec3( 0.4f, 5.0f, 0.0f ), Vec3::V_Down ), cylinder, hit ) );
	EXPECT_NEAR( hit.distance, 4.0f, 1e-5f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Up, 1e-5f ) );
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.4f, -5.0f, 0.0f ), Vec3::V_Up ), cylinder, hit ) );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Down, 1e-5f ) );
	EXPECT_FALSE( Raycast( Ray( Vec3( 0.6f, 5.0f, 0.0f ), Vec3::V_Down ), cylinder, hit ) );
	EXPECT_FALSE( Raycast( Ray( Vec3( 0.0f, 5.0f, 0.0f ), Vec3::V_Up ), cylinder, hit ) );

	// Note: The ray starts above the top cap and out of the side, and enters through the side
	ASSERT_TRUE( Raycast( Ray( Vec3( 1.5f, 1.5f, 0.0f ), Normalize( Vec3( -1.0f, -1.0f, 0.0f ) ) ), cylinder, hit ) );
	EXPECT_TRUE( IsClose( hit.point, Vec3( 0.5f, 0.5f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Right, 1e-5f ) );

	ASSERT_TRUE( Raycast( Ray( Vec3( 0.2f, 0.9f, 0.0f ), Vec3::V_Up ), cylinder, hit ) );
	EXPECT_EQ( hit.distance, 0.0f );

	ExpectHitsWhereTheRayEnters( Cylinder( Segment( Vec3( -0.8f, -0.4f, 0.2f ), Vec3( 0.6f, 0.9f, -0.3f ) ), 0.6f ) );
}

TEST( RaycastTests, ATriangleIsHitFromEitherSideWithinItsEdges )
{
	const Triangle triangle( Vec3( -1.0f, 0.0f, -1.0f ), Vec3( 1.0f, 0.0f, -1.0f ), Vec3( 0.0f, 0.0f, 1.0f ) );
	RayHit         hit;
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.0f, 2.0f, 0.0f ), Vec3::V_Down ), triangle, hit ) );
	EXPECT_NEAR( hit.distance, 2.0f, 1e-6f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Up, 1e-6f ) );

	ASSERT_TRUE( Raycast( Ray( Vec3( 0.0f, -2.0f, 0.0f ), Vec3::V_Up ), triangle, hit ) );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Down, 1e-6f ) );

	// Note: Rays that hit a corner and an edge, one just outside, a parallel one, and a triangle without area
	EXPECT_TRUE( Raycast( Ray( Vec3( 1.0f, 2.0f, -1.0f ), Vec3::V_Down ), triangle, hit ) );
	EXPECT_TRUE( Raycast( Ray( Vec3( 0.0f, 2.0f, -1.0f ), Vec3::V_Down ), triangle, hit ) );
	EXPECT_FALSE( Raycast( Ray( Vec3( 0.0f, 2.0f, -1.01f ), Vec3::V_Down ), triangle, hit ) );
	EXPECT_FALSE( Raycast( Ray( Vec3( -5.0f, 0.0f, 0.0f ), Vec3::V_Right ), triangle, hit ) );
	EXPECT_FALSE( Raycast( Ray( Vec3( 0.0f, 2.0f, 0.0f ), Vec3::V_Down ), Triangle( Vec3::V_Zero, Vec3::V_Right, Vec3( 2.0f, 0.0f, 0.0f ) ), hit ) );
}

TEST( RaycastTests, AMeshGivesItsNearestTriangle )
{
	ModelDefinition definition;
	ModelDrawData   data;
	ASSERT_TRUE( ObjFile::Import( GAIA3_ASSETS_PATH "models/cube.obj", definition, data ) );

	RayHit hit;
	u32    triangle = 0;
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.3f, 0.2f, 5.0f ), Vec3::V_Front ), data.positions, data.indices, hit, triangle ) );
	EXPECT_NEAR( hit.distance, 4.5f, 1e-5f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Back, 1e-5f ) );

	// Note: The triangle that was hit is on the front face, as all its corners have a z of 0.5
	ASSERT_LT( triangle * 3 + 2, data.indices.size() );
	for( u32 corner = 0; corner < 3; ++corner )
	{
		EXPECT_NEAR( data.positions[data.indices[triangle * 3 + corner]].z, 0.5f, 1e-6f );
	}

	EXPECT_FALSE( Raycast( Ray( Vec3( 3.0f, 0.0f, 5.0f ), Vec3::V_Front ), data.positions, data.indices, hit, triangle ) );
	EXPECT_FALSE( Raycast( Ray( Vec3::V_Zero, Vec3::V_Front ), std::vector<Vec3>(), std::vector<u32>(), hit, triangle ) );
}

TEST( RaycastTests, AScreenRayGoesFromTheNearPlaneThroughThePixel )
{
	// Note: Looks down -Z with 90 degrees of view, from 1 to 10
	const Matrix44 projection = MakePerspective( ToRadians( 90.0f ), 1.0f, 1.0f, 10.0f );
	Ray            ray;
	ASSERT_TRUE( MakeScreenRay( projection, Vec2( 50.0f, 50.0f ), Vec2( 100.0f, 100.0f ), ray ) );
	EXPECT_TRUE( IsClose( ray.origin, Vec3( 0.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( ray.direction, Vec3::V_Front, 1e-5f ) );

	// Note: The ray of the top left pixel goes along the top left edge of the frustum
	ASSERT_TRUE( MakeScreenRay( projection, Vec2::V_Zero, Vec2( 100.0f, 100.0f ), ray ) );
	EXPECT_TRUE( IsClose( ray.origin, Vec3( -1.0f, 1.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( ray.direction, Normalize( Vec3( -1.0f, 1.0f, -1.0f ) ), 1e-5f ) );

	// Note: When the camera moves, its view is part of the matrix
	const Matrix44 view = Inverse( MakeTranslation( Vec3( 0.0f, 0.0f, 5.0f ) ) );
	ASSERT_TRUE( MakeScreenRay( projection * view, Vec2( 50.0f, 50.0f ), Vec2( 100.0f, 100.0f ), ray ) );
	EXPECT_TRUE( IsClose( ray.origin, Vec3( 0.0f, 0.0f, 4.0f ), 1e-4f ) );

	EXPECT_FALSE( MakeScreenRay( projection, Vec2::V_Zero, Vec2::V_Zero, ray ) );
	Matrix44 flattened = projection;
	flattened[2]       = Vec4( 0.0f, 0.0f, 0.0f, 0.0f );
	EXPECT_FALSE( MakeScreenRay( flattened, Vec2::V_Zero, Vec2( 100.0f, 100.0f ), ray ) );
}
