#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/sphere.h>
#include <core/math/vectorTransforms.h>

#include <math.h>

TEST( SphereTests, AnEvenScaleMovesAndSizesItExactly )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 0.0f, 5.0f, 0.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) * MakeScale( Vec3( 3.0f, 3.0f, 3.0f ) );
	const Sphere   sphere( Vec3( 1.0f, 0.0f, 0.0f ), 2.0f );
	const Sphere   moved = sphere.Transformed( matrix );

	EXPECT_NEAR( moved.radius, 6.0f, 1e-5f );
	EXPECT_TRUE( IsClose( moved.center, TransformPoint( matrix, sphere.center ), 1e-5f ) );
	EXPECT_NEAR( moved.center.Distance( Vec3( 0.0f, 5.0f, 0.0f ) ), 3.0f, 1e-5f );
}

TEST( SphereTests, AnUnevenScaleGrowsItToTheLargestAxis )
{
	const Matrix44 matrix = MakeRotation( GetQuatFromEuler( Vec3( 30.0f, 0.0f, 45.0f ) ) ) * MakeScale( Vec3( 1.0f, 3.0f, 2.0f ) );
	const Sphere   sphere( Vec3( 1.0f, 2.0f, 3.0f ), 0.5f );
	const Sphere   moved = sphere.Transformed( matrix );
	EXPECT_NEAR( moved.radius, 1.5f, 1e-5f );

	// Note: Every point of the original sphere is inside once it is stretched
	for( float yaw = 0.0f; yaw < 360.0f; yaw += 30.0f )
	{
		for( float pitch = -90.0f; pitch <= 90.0f; pitch += 30.0f )
		{
			const Vec3 surface = sphere.center + MakeDirection( yaw, pitch ) * Scalar( sphere.radius );
			EXPECT_LE( moved.center.Distance( TransformPoint( matrix, surface ) ), moved.radius + 1e-5f );
		}
	}
}
