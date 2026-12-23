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

// Note: Spread values from -1 to 1, the same for the same i
float GetSample( int i )
{
	return sinf( static_cast<float>( i ) * 12.9898f + 78.233f );
}

Vec3 GetSampleVector( int i )
{
	return Vec3( GetSample( i ), GetSample( i + 1 ), GetSample( i + 2 ) );
}

// Note: A ray that misses never reaches the shape, checked with closest points sampled along it. One that hits comes
// within a tolerance of it there, as a grazing ray can cross it between two samples, and is hit where it enters
template <typename Shape>
void ExpectHitsWhereTheRayEnters( const Shape& shape )
{
	int hits   = 0;
	int misses = 0;
	for( int i = 0; i < 200; ++i )
	{
		// Note: From around the shape, aimed at points spread within 2 of the origin, so some miss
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
			// Note: On the surface, with the ray outside just before it and the normal facing the ray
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

	// Note: Starting on it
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

	// Note: Grazing it, pointing away from it, and passing by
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

	// Note: Along a face, outside a face's slab, pointing away, and from inside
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

	// Note: The same ray in the box's space, against the box at the origin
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

	// Note: Down its axis, the top end's sphere is hit first
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.0f, 5.0f, 0.0f ), Vec3::V_Down ), capsule, hit ) );
	EXPECT_NEAR( hit.distance, 3.5f, 1e-5f );
	EXPECT_TRUE( IsClose( hit.normal, Vec3::V_Up, 1e-5f ) );

	ASSERT_TRUE( Raycast( Ray( Vec3( 5.0f, 1.3f, 0.0f ), Vec3::V_Left ), capsule, hit ) );
	EXPECT_NEAR( hit.point.y, 1.3f, 1e-5f );
	EXPECT_NEAR( hit.point.x, 0.4f, 1e-4f );

	EXPECT_FALSE( Raycast( Ray( Vec3( 5.0f, 1.6f, 0.0f ), Vec3::V_Left ), capsule, hit ) );
	ASSERT_TRUE( Raycast( Ray( Vec3( 0.2f, 0.0f, 0.0f ), Vec3::V_Up ), capsule, hit ) );
	EXPECT_EQ( hit.distance, 0.0f );

	// Note: With ends that meet it is a sphere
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

	// Note: From past an end and past its side, in through the side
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

	// Note: On a corner and an edge, just outside, parallel, and with no area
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

	// Note: The hit triangle is on the front face, as its corners are all at z 0.5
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
	// Note: Looking down -Z, a right angle across, from 1 to 10
	const Matrix44 projection = MakePerspective( ToRadians( 90.0f ), 1.0f, 1.0f, 10.0f );
	Ray            ray;
	ASSERT_TRUE( MakeScreenRay( projection, Vec2( 50.0f, 50.0f ), Vec2( 100.0f, 100.0f ), ray ) );
	EXPECT_TRUE( IsClose( ray.origin, Vec3( 0.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( ray.direction, Vec3::V_Front, 1e-5f ) );

	// Note: The top left pixel's ray is along the frustum's top left edge
	ASSERT_TRUE( MakeScreenRay( projection, Vec2::V_Zero, Vec2( 100.0f, 100.0f ), ray ) );
	EXPECT_TRUE( IsClose( ray.origin, Vec3( -1.0f, 1.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( ray.direction, Normalize( Vec3( -1.0f, 1.0f, -1.0f ) ), 1e-5f ) );

	// Note: A moved camera's view is in the view projection
	const Matrix44 view = Inverse( MakeTranslation( Vec3( 0.0f, 0.0f, 5.0f ) ) );
	ASSERT_TRUE( MakeScreenRay( projection * view, Vec2( 50.0f, 50.0f ), Vec2( 100.0f, 100.0f ), ray ) );
	EXPECT_TRUE( IsClose( ray.origin, Vec3( 0.0f, 0.0f, 4.0f ), 1e-4f ) );

	EXPECT_FALSE( MakeScreenRay( projection, Vec2::V_Zero, Vec2::V_Zero, ray ) );
	Matrix44 flattened = projection;
	flattened[2]       = Vec4( 0.0f, 0.0f, 0.0f, 0.0f );
	EXPECT_FALSE( MakeScreenRay( flattened, Vec2::V_Zero, Vec2( 100.0f, 100.0f ), ray ) );
}
