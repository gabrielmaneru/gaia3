#include "testAsserts.h"

#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/ray.h>

TEST( RayTests, TheDirectionIsMadeUnitLength )
{
	const Ray ray( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 0.0f, 0.0f, 5.0f ) );
	EXPECT_TRUE( ray.origin == Vec3( 1.0f, 2.0f, 3.0f ) );
	EXPECT_TRUE( ray.direction == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( ray.GetPoint( 2.0f ), Vec3( 1.0f, 2.0f, 5.0f ), 1e-6f ) );
	EXPECT_TRUE( ray.GetPoint( 0.0f ) == ray.origin );

	// Note: The default ray looks forward from the origin
	EXPECT_TRUE( Ray().origin == Vec3::V_Zero );
	EXPECT_TRUE( Ray().direction == Vec3::V_Front );
}

TEST( RayTests, AZeroDirectionAsserts )
{
	ExpectAsserts expected( 1 );
	Ray( Vec3::V_One, Vec3::V_Zero );
}

TEST( RayTests, ATransformedRayGoesThroughTheMovedPoints )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 10.0f, 50.0f, -20.0f ) ) ) * MakeScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	const Ray      ray( Vec3( 0.5f, -1.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ) );
	const Ray      moved = ray.Transformed( matrix );

	EXPECT_NEAR( moved.direction.Length(), 1.0f, 1e-6f );
	EXPECT_TRUE( IsClose( moved.origin, TransformPoint( matrix, ray.origin ), 1e-5f ) );

	// Note: The scale is 2, so a point at 1 along the ray is at 2 along the transformed one
	EXPECT_TRUE( IsClose( moved.GetPoint( 2.0f ), TransformPoint( matrix, ray.GetPoint( 1.0f ) ), 1e-5f ) );
}
