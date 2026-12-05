#include "testHelpers.h"

#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/transform.h>

TEST( MatrixTransformsTests, RotationOrdersTurnTheirFirstAxisFirst )
{
	// Note: XYZ takes Y to Z then Z to X, ZYX leaves Y then takes it to Z
	const Vec3 degrees( 90.0f, 90.0f, 0.0f );
	EXPECT_TRUE( IsClose( TransformPoint( MakeEulerRotation( degrees, EulerOrder::XYZ ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( MakeEulerRotation( degrees, EulerOrder::ZYX ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( MatrixTransformsTests, EulerAnglesComeBackInEveryRotationOrder )
{
	// Note: A quarter middle turn has many angles for the same rotation, so matrices are compared
	static constexpr int kAxesByOrder[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 2, 0 }, { 1, 0, 2 }, { 2, 0, 1 }, { 2, 1, 0 } };
	const float          turns[][3]         = { { 30.0f, -50.0f, 70.0f }, { -120.0f, 10.0f, 160.0f }, { 20.0f, 90.0f, 40.0f }, { 20.0f, -90.0f, 40.0f }, { 0.0f, 0.0f, 0.0f } };
	for( int index = 0; index < 6; ++index )
	{
		const EulerOrder order = static_cast<EulerOrder>( index );
		for( const auto& turn : turns )
		{
			float values[3]                = {};
			values[kAxesByOrder[index][0]] = turn[0];
			values[kAxesByOrder[index][1]] = turn[1];
			values[kAxesByOrder[index][2]] = turn[2];

			const Matrix44 rotation = MakeEulerRotation( Vec3( values[0], values[1], values[2] ), order );
			const Vec3     found    = GetEulerDegrees( rotation, order );
			EXPECT_TRUE( IsClose( MakeEulerRotation( found, order ), rotation, 1e-4f ) ) << "order " << index << " turns " << turn[0] << ", " << turn[1] << ", " << turn[2];
		}
	}
}

TEST( MatrixTransformsTests, PointsMoveWithTheTranslationAndDirectionsDont )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) * MakeScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	EXPECT_TRUE( IsClose( TransformPoint( matrix, Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 3.0f, 2.0f, 3.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( TransformDirection( matrix, Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 2.0f, 0.0f, 0.0f ), 1e-6f ) );
}

TEST( MatrixTransformsTests, ATransformMovesPointsLikeItsMatrix )
{
	const Transform transform( Vec3( 1.0f, 2.0f, 3.0f ), QuatFromEuler( Vec3( 10.0f, 50.0f, -30.0f ) ), Vec3( 2.0f, 0.5f, 3.0f ) );
	const Matrix44  matrix = transform.ToMatrix44();
	const Vec3      point( 0.3f, -1.2f, 2.0f );
	EXPECT_TRUE( IsClose( TransformPoint( transform, point ), TransformPoint( matrix, point ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformDirection( transform, point ), TransformDirection( matrix, point ), 1e-5f ) );
}

TEST( MatrixTransformsTests, ARotationMatrixTurnsLikeItsQuaternion )
{
	const Quat rotation = QuatFromEuler( Vec3( 20.0f, -70.0f, 45.0f ) );
	const Vec3 point( 1.0f, 2.0f, -3.0f );
	EXPECT_TRUE( IsClose( TransformPoint( MakeRotation( rotation ), point ), rotation.Rotate( point ), 1e-5f ) );
	EXPECT_TRUE( IsClose( MakeRotation( Quat() ), Matrix44(), 1e-6f ) );
}

TEST( MatrixTransformsTests, AQuaternionGivesTheSameEulerAnglesAsItsMatrix )
{
	const Quat rotation = Transform::FromMatrix44( MakeEulerRotation( Vec3( 10.0f, 20.0f, 30.0f ), EulerOrder::ZYX ) ).rotation;
	EXPECT_TRUE( IsClose( GetEulerDegrees( rotation, EulerOrder::ZYX ), Vec3( 10.0f, 20.0f, 30.0f ), 1e-3f ) );
}

TEST( MatrixTransformsTests, OnlyAnOrthographicProjectionKeepsW )
{
	EXPECT_TRUE( IsOrthographic( Orthographic( -1.0f, 1.0f, -1.0f, 1.0f, 0.1f, 10.0f ) ) );
	EXPECT_FALSE( IsOrthographic( Perspective( ToRadians( 60.0f ), 1.0f, 0.1f, 10.0f ) ) );
}

TEST( MatrixTransformsTests, ATransformInTheWorldMovesPointsByTheSameAmount )
{
	const Matrix44 move = MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( TransformPoint( TransformInSpace( move, Matrix44() ), Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 2.0f, 0.0f ), 1e-5f ) );
}

TEST( MatrixTransformsTests, ATransformFollowsTheSpaceItIsSeenFrom )
{
	// Note: Shown twice as big, a move of 2 in the world is 1 inside
	const Matrix44 space = Transform( Vec3( 5.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ).ToMatrix44();
	const Vec3     moved = TransformPoint( TransformInSpace( MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ), space ), Vec3::V_Zero );
	EXPECT_TRUE( IsClose( moved, Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( space, moved ), Vec3( 5.0f, 2.0f, 0.0f ), 1e-5f ) );
}

TEST( MatrixTransformsTests, ATransformRotatesAroundItsPivot )
{
	// Note: A quarter turn around Y about 1, 0, 0 takes 2, 0, 0 to 1, 0, -1
	const Matrix44 start   = MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) );
	const Matrix44 current = start * MakeEulerRotation( Vec3( 0.0f, 90.0f, 0.0f ), EulerOrder::XYZ );
	const Matrix44 move    = TransformInSpace( current * start.Inverse(), Matrix44() );
	EXPECT_TRUE( IsClose( TransformPoint( move, Vec3( 2.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( move, Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}
