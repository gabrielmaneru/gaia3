#include "testAsserts.h"

#include <gtest/gtest.h>

#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/shapes/ray.h>

TEST( RayTests, TheDirectionIsMadeUnitLength )
{
	const Ray ray( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 0.0f, 0.0f, 5.0f ) );
	EXPECT_TRUE( ray.origin == Vec3( 1.0f, 2.0f, 3.0f ) );
	EXPECT_TRUE( ray.direction == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( ray.GetPoint( 2.0f ), Vec3( 1.0f, 2.0f, 5.0f ), 1e-6f ) );
	EXPECT_TRUE( ray.GetPoint( 0.0f ) == ray.origin );

	// Note: A default ray looks forward from the origin
	EXPECT_TRUE( Ray().origin == Vec3::V_Zero );
	EXPECT_TRUE( Ray().direction == Vec3::V_Front );
}

TEST( RayTests, AZeroDirectionAsserts )
{
	ExpectAsserts      expected( 1 );
	[[maybe_unused]] const Ray ray( Vec3::V_One, Vec3::V_Zero );
}

TEST( RayTests, ATransformedRayGoesThroughTheMovedPoints )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) * MakeRotation( QuatFromEuler( Vec3( 10.0f, 50.0f, -20.0f ) ) ) * MakeScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	const Ray      ray( Vec3( 0.5f, -1.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ) );
	const Ray      moved = ray.Transformed( matrix );

	EXPECT_NEAR( moved.direction.Length(), 1.0f, 1e-6f );
	EXPECT_TRUE( IsClose( moved.origin, TransformPoint( matrix, ray.origin ), 1e-5f ) );

	// Note: Twice the size, a point one along the ray is two along the moved one
	EXPECT_TRUE( IsClose( moved.GetPoint( 2.0f ), TransformPoint( matrix, ray.GetPoint( 1.0f ) ), 1e-5f ) );
}
