#include "testAsserts.h"

#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/plane.h>

#include <math.h>

TEST( PlaneTests, TheNormalIsMadeUnitLengthWithItsDistance )
{
	// Note: 2y = 4 is the plane y = 2
	const Plane plane( Vec3( 0.0f, 2.0f, 0.0f ), 4.0f );
	EXPECT_TRUE( plane.normal == Vec3::V_Up );
	EXPECT_FLOAT_EQ( plane.distance, 2.0f );
	EXPECT_FLOAT_EQ( plane.GetSignedDistance( Vec3( 5.0f, 2.0f, -3.0f ) ), 0.0f );

	// Note: The default plane is the ground, facing up
	EXPECT_TRUE( Plane().normal == Vec3::V_Up );
	EXPECT_FLOAT_EQ( Plane().distance, 0.0f );
}

TEST( PlaneTests, DistancesArePositiveInFrontAndNegativeBehind )
{
	const Plane plane = Plane::FromPointAndNormal( Vec3( 0.0f, 3.0f, 0.0f ), Vec3( 0.0f, 5.0f, 0.0f ) );
	EXPECT_FLOAT_EQ( plane.distance, 3.0f );
	EXPECT_FLOAT_EQ( plane.GetSignedDistance( Vec3( 0.0f, 5.0f, 0.0f ) ), 2.0f );
	EXPECT_FLOAT_EQ( plane.GetSignedDistance( Vec3( 1.0f, 3.0f, 7.0f ) ), 0.0f );
	EXPECT_FLOAT_EQ( plane.GetSignedDistance( Vec3::V_Zero ), -3.0f );

	// Note: The normal can have any direction, not only the ones of the axes
	const Plane tilted = Plane::FromPointAndNormal( Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 1.0f, 1.0f, 0.0f ) );
	EXPECT_NEAR( tilted.GetSignedDistance( Vec3::V_Zero ), -sqrtf( 2.0f ), 1e-6f );
	EXPECT_NEAR( tilted.GetSignedDistance( Vec3( 2.0f, 0.0f, 5.0f ) ), 0.0f, 1e-6f );
}

TEST( PlaneTests, ThreePointsFaceTheSideTheyTurnCounterclockwiseFrom )
{
	const Plane plane = Plane::FromPoints( Vec3( 0.0f, 0.0f, 1.0f ), Vec3( 1.0f, 0.0f, 1.0f ), Vec3( 0.0f, 1.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( plane.normal, Vec3( 0.0f, 0.0f, 1.0f ), 1e-6f ) );
	EXPECT_FLOAT_EQ( plane.distance, 1.0f );

	const Plane reversed = Plane::FromPoints( Vec3( 0.0f, 0.0f, 1.0f ), Vec3( 0.0f, 1.0f, 1.0f ), Vec3( 1.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( reversed.normal, Vec3( 0.0f, 0.0f, -1.0f ), 1e-6f ) );
	EXPECT_FLOAT_EQ( reversed.distance, -1.0f );
}

TEST( PlaneTests, NoDirectionAsserts )
{
	ExpectAsserts expected( 3 );
	Plane( Vec3::V_Zero, 1.0f );
	Plane::FromPointAndNormal( Vec3::V_One, Vec3::V_Zero );
	Plane::FromPoints( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 1.0f, 1.0f ), Vec3( 2.0f, 2.0f, 2.0f ) );
}

TEST( PlaneTests, ATransformedPlaneHoldsTheMovedPoints )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 1.0f, -2.0f, 3.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 20.0f, 40.0f, 60.0f ) ) ) * MakeScale( Vec3( 3.0f, 0.5f, 2.0f ) );
	const Vec3     a( 1.0f, 0.0f, 0.0f );
	const Vec3     b( 0.0f, 2.0f, 0.0f );
	const Vec3     c( 0.0f, 0.0f, 3.0f );
	const Plane    plane = Plane::FromPoints( a, b, c );
	const Plane    moved = plane.Transformed( matrix );

	// Note: Also with an uneven scale, as the normal uses the inverse transpose
	EXPECT_NEAR( moved.normal.Length(), 1.0f, 1e-6f );
	for( const Vec3& point : { a, b, c } )
	{
		EXPECT_NEAR( moved.GetSignedDistance( TransformPoint( matrix, point ) ), 0.0f, 1e-4f );
	}

	// Note: What was in front of the plane is still in front, at the distance after the transform
	const Plane expected = Plane::FromPoints( TransformPoint( matrix, a ), TransformPoint( matrix, b ), TransformPoint( matrix, c ) );
	EXPECT_TRUE( IsClose( moved.normal, expected.normal, 1e-5f ) );
	EXPECT_NEAR( moved.distance, expected.distance, 1e-4f );
	EXPECT_GT( moved.GetSignedDistance( TransformPoint( matrix, Vec3::V_One ) ), 0.0f );
}

TEST( PlaneTests, AMatrixThatFlattensAssertsAndKeepsThePlane )
{
	ExpectAsserts expected( 1 );
	const Plane   plane = Plane::FromPointAndNormal( Vec3::V_One, Vec3::V_Up );
	const Plane   moved = plane.Transformed( MakeScale( Vec3( 1.0f, 0.0f, 1.0f ) ) );
	EXPECT_TRUE( moved.normal == plane.normal );
	EXPECT_FLOAT_EQ( moved.distance, plane.distance );
}
