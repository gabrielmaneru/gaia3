#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/geometry/polygon.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/capsule.h>
#include <core/math/vectorTransforms.h>

#include <math.h>

TEST( CapsuleTests, TheSegmentMovesAndTheRadiusGrowsToTheLargestAxis )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 0.0f, 1.0f, 0.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) ) * MakeScale( Vec3( 2.0f, 4.0f, 1.0f ) );
	const Capsule  capsule( Segment( Vec3( 0.0f, -1.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) ), 0.5f );
	const Capsule  moved = capsule.Transformed( matrix );

	EXPECT_TRUE( IsClose( moved.segment.a, TransformPoint( matrix, capsule.segment.a ), 1e-5f ) );
	EXPECT_TRUE( IsClose( moved.segment.b, TransformPoint( matrix, capsule.segment.b ), 1e-5f ) );
	EXPECT_NEAR( moved.radius, 2.0f, 1e-5f );

	// Note: Every point of the original capsule is inside once it is stretched
	for( float yaw = 0.0f; yaw < 360.0f; yaw += 30.0f )
	{
		for( float pitch = -90.0f; pitch <= 90.0f; pitch += 30.0f )
		{
			for( float t = 0.0f; t <= 1.0f; t += 0.25f )
			{
				const Vec3 surface = capsule.segment.GetPoint( t ) + MakeDirection( yaw, pitch ) * Scalar( capsule.radius );
				EXPECT_LE( sqrtf( GetDistanceToSegmentSq( TransformPoint( matrix, surface ), moved.segment.a, moved.segment.b ) ), moved.radius + 1e-5f );
			}
		}
	}
}
