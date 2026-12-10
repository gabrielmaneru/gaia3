#include <gtest/gtest.h>

#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/shapes/sphere.h>
#include <math/vectorTransforms.h>

#include <math.h>

TEST( SphereTests, AnEvenScaleMovesAndSizesItExactly )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 0.0f, 5.0f, 0.0f ) ) * MakeRotation( QuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) * MakeScale( Vec3( 3.0f, 3.0f, 3.0f ) );
	const Sphere   sphere( Vec3( 1.0f, 0.0f, 0.0f ), 2.0f );
	const Sphere   moved = sphere.Transformed( matrix );

	EXPECT_NEAR( moved.radius, 6.0f, 1e-5f );
	EXPECT_TRUE( IsClose( moved.center, TransformPoint( matrix, sphere.center ), 1e-5f ) );
	EXPECT_NEAR( moved.center.Distance( Vec3( 0.0f, 5.0f, 0.0f ) ), 3.0f, 1e-5f );
}

TEST( SphereTests, AnUnevenScaleGrowsItToTheLargestAxis )
{
	const Matrix44 matrix = MakeRotation( QuatFromEuler( Vec3( 30.0f, 0.0f, 45.0f ) ) ) * MakeScale( Vec3( 1.0f, 3.0f, 2.0f ) );
	const Sphere   sphere( Vec3( 1.0f, 2.0f, 3.0f ), 0.5f );
	const Sphere   moved = sphere.Transformed( matrix );
	EXPECT_NEAR( moved.radius, 1.5f, 1e-5f );

	// Note: Every point of the stretched sphere is inside
	for( float yaw = 0.0f; yaw < 360.0f; yaw += 30.0f )
	{
		for( float pitch = -90.0f; pitch <= 90.0f; pitch += 30.0f )
		{
			const Vec3 surface = sphere.center + GetDirectionFromAngles( yaw, pitch ) * Scalar( sphere.radius );
			EXPECT_LE( moved.center.Distance( TransformPoint( matrix, surface ) ), moved.radius + 1e-5f );
		}
	}
}
