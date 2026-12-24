#include "testHelpers.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/scaledTransform.h>
#include <core/math/vectorTransforms.h>

#include <math.h>

TEST( MatrixTransformsTests, PointsMoveWithTheTranslationAndDirectionsDont )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) * MakeScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	EXPECT_TRUE( IsClose( TransformPoint( matrix, Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 3.0f, 2.0f, 3.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( TransformDirection( matrix, Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 2.0f, 0.0f, 0.0f ), 1e-6f ) );
}

TEST( MatrixTransformsTests, ATransformMovesPointsLikeItsMatrix )
{
	const ScaledTransform transform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 10.0f, 50.0f, -30.0f ) ), Vec3( 2.0f, 0.5f, 3.0f ) );
	const Matrix44        matrix = GetMatrix44FromScaledTransform( transform );
	const Vec3            point( 0.3f, -1.2f, 2.0f );
	EXPECT_TRUE( IsClose( TransformPoint( transform, point ), TransformPoint( matrix, point ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformDirection( transform, point ), TransformDirection( matrix, point ), 1e-5f ) );
}

TEST( MatrixTransformsTests, ARotationMatrixTurnsLikeItsQuaternion )
{
	const Quat rotation = GetQuatFromEuler( Vec3( 20.0f, -70.0f, 45.0f ) );
	const Vec3 point( 1.0f, 2.0f, -3.0f );
	EXPECT_TRUE( IsClose( TransformPoint( MakeRotation( rotation ), point ), rotation.Rotate( point ), 1e-5f ) );
	EXPECT_TRUE( IsClose( MakeRotation( Quat() ), Matrix44(), 1e-6f ) );
}

TEST( MatrixTransformsTests, OnlyAnOrthographicProjectionKeepsW )
{
	EXPECT_TRUE( IsOrthographic( MakeOrthographic( -1.0f, 1.0f, -1.0f, 1.0f, 0.1f, 10.0f ) ) );
	EXPECT_FALSE( IsOrthographic( MakePerspective( ToRadians( 60.0f ), 1.0f, 0.1f, 10.0f ) ) );
}

TEST( MatrixTransformsTests, ATransformInTheWorldMovesPointsByTheSameAmount )
{
	const Matrix44 move = MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) );
	EXPECT_TRUE( IsClose( TransformPoint( TransformInSpace( move, Matrix44() ), Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 2.0f, 0.0f ), 1e-5f ) );
}

TEST( MatrixTransformsTests, ATransformFollowsTheSpaceItIsSeenFrom )
{
	// Note: This space shows things twice as large, so moving 2 in the world is moving 1 in it
	const Matrix44 space = GetMatrix44FromScaledTransform( ScaledTransform( Vec3( 5.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ) );
	const Vec3     moved = TransformPoint( TransformInSpace( MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ), space ), Vec3::V_Zero );
	EXPECT_TRUE( IsClose( moved, Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( space, moved ), Vec3( 5.0f, 2.0f, 0.0f ), 1e-5f ) );
}

TEST( MatrixTransformsTests, ATransformRotatesAroundItsPivot )
{
	// Note: A quarter turn around Y with its center at 1, 0, 0 takes 2, 0, 0 to 1, 0, -1
	const Matrix44 start   = MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) );
	const Matrix44 current = start * GetMatrix44FromEuler( Vec3( 0.0f, 90.0f, 0.0f ), EulerOrder::XYZ );
	const Matrix44 move    = TransformInSpace( current * Inverse( start ), Matrix44() );
	EXPECT_TRUE( IsClose( TransformPoint( move, Vec3( 2.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( move, Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( MatrixTransformsTests, NormalsStayAtRightAnglesUnderStretching )
{
	// Note: When a slope is stretched along X, its normal leans toward Y
	const Matrix44 stretch = MakeScale( Vec3( 2.0f, 1.0f, 1.0f ) );
	Matrix33       normalMatrix;
	ASSERT_TRUE( GetNormalMatrix( stretch, normalMatrix ) );

	const Vec3 surface = TransformDirection( stretch, Vec3( 1.0f, -1.0f, 0.0f ) );
	const Vec3 normal  = normalMatrix * Vec3( 1.0f, 1.0f, 0.0f );
	EXPECT_NEAR( Dot( surface, normal ), 0.0f, 1e-6f );

	EXPECT_FALSE( GetNormalMatrix( MakeScale( Vec3( 1.0f, 0.0f, 1.0f ) ), normalMatrix ) );
}

TEST( MatrixTransformsTests, NormalsStayAtRightAnglesWhenTurnedAndStretched )
{
	// Note: With a turn and then a stretch the matrix isn't symmetric, so without the transpose the normals would be wrong
	const Matrix44 matrix = MakeScale( Vec3( 3.0f, 1.0f, 0.5f ) ) * GetMatrix44FromEuler( Vec3( 30.0f, 45.0f, 10.0f ), EulerOrder::XYZ );
	Matrix33       normalMatrix;
	ASSERT_TRUE( GetNormalMatrix( matrix, normalMatrix ) );

	const Vec3 normal( 1.0f, 2.0f, 3.0f );
	for( const Vec3& along : { Vec3( 2.0f, -1.0f, 0.0f ), Vec3( 3.0f, 0.0f, -1.0f ), Vec3( 0.0f, 3.0f, -2.0f ) } )
	{
		EXPECT_NEAR( Dot( TransformDirection( matrix, along ), normalMatrix * normal ), 0.0f, 1e-5f );
	}
}

TEST( MatrixTransformsTests, TheMaxScaleIsTheLargestStretch )
{
	EXPECT_NEAR( GetMaxScale( Matrix44() ), 1.0f, 1e-6f );
	EXPECT_NEAR( GetMaxScale( MakeScale( Vec3( 2.0f, 2.0f, 2.0f ) ) ), 2.0f, 1e-6f );

	// Note: A translation doesn't change it, a rotation keeps the scale, and a mirror counts by its size
	const Matrix44 turned = MakeTranslation( Vec3( 5.0f, 6.0f, 7.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 20.0f, 30.0f, 40.0f ) ) ) * MakeScale( Vec3( 1.0f, 3.0f, 2.0f ) );
	EXPECT_NEAR( GetMaxScale( turned ), 3.0f, 1e-5f );
	EXPECT_NEAR( GetMaxScale( MakeScale( Vec3( -4.0f, 1.0f, 1.0f ) ) ), 4.0f, 1e-6f );
	EXPECT_NEAR( GetMaxScale( MakeScale( Vec3( 0.0f, 0.0f, 0.0f ) ) ), 0.0f, 1e-6f );
}

TEST( MatrixTransformsTests, TheMaxScaleIsNeverLessThanAShearStretches )
{
	// Note: Adding y to x stretches (1, 1.618) by the golden ratio, which is more than the length of any column
	const Matrix44 shear( Vec4( 1.0f, 0.0f, 0.0f, 0.0f ), Vec4( 1.0f, 1.0f, 0.0f, 0.0f ), Vec4( 0.0f, 0.0f, 1.0f, 0.0f ), Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );
	const float    maxScale = GetMaxScale( shear );
	EXPECT_GE( maxScale, 1.618034f );
	EXPECT_LE( maxScale, 2.0f );

	for( float yaw = 0.0f; yaw < 360.0f; yaw += 10.0f )
	{
		for( float pitch = -90.0f; pitch <= 90.0f; pitch += 10.0f )
		{
			EXPECT_LE( TransformDirection( shear, MakeDirection( yaw, pitch ) ).Length(), maxScale + 1e-5f );
		}
	}
}

TEST( MatrixTransformsTests, SortingAxesMovesEachWithItsSize )
{
	Matrix33 axes;
	Vec3     sizes( 1.0f, 3.0f, 2.0f );
	SortAxesBySize( axes, sizes );

	EXPECT_TRUE( sizes == Vec3( 3.0f, 2.0f, 1.0f ) );
	EXPECT_TRUE( IsClose( axes[0], Vec3::V_Up, 1e-6f ) );
	EXPECT_TRUE( IsClose( axes[1], Vec3::V_Back, 1e-6f ) );
	EXPECT_TRUE( IsClose( axes[2], Vec3::V_Right, 1e-6f ) );
}

TEST( MatrixTransformsTests, SortingAxesNeverMirrorsThem )
{
	// Note: For every order of three sizes, the result has to be a rotation and never a mirror
	const Vec3 orders[] = { Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 1.0f, 3.0f, 2.0f ), Vec3( 2.0f, 1.0f, 3.0f ), Vec3( 2.0f, 3.0f, 1.0f ), Vec3( 3.0f, 1.0f, 2.0f ), Vec3( 3.0f, 2.0f, 1.0f ) };
	for( const Vec3& order : orders )
	{
		Matrix33 axes  = GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 20.0f, 40.0f, 60.0f ) ) );
		Vec3     sizes = order;
		SortAxesBySize( axes, sizes );
		EXPECT_TRUE( sizes == Vec3( 3.0f, 2.0f, 1.0f ) );
		EXPECT_NEAR( axes.Determinant(), 1.0f, 1e-5f );
	}
}

TEST( MatrixTransformsTests, ADiagonalMatrixGivesItsAxesLargestFirst )
{
	const Matrix33 diagonal( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 3.0f, 0.0f ), Vec3( 0.0f, 0.0f, 2.0f ) );
	Matrix33       vectors;
	Vec3           values;
	GetEigenDecomposition( diagonal, vectors, values );

	EXPECT_TRUE( IsClose( values, Vec3( 3.0f, 2.0f, 1.0f ), 1e-6f ) );
	EXPECT_NEAR( fabsf( vectors.col[0].y ), 1.0f, 1e-6f );
	EXPECT_NEAR( fabsf( vectors.col[1].z ), 1.0f, 1e-6f );
	EXPECT_NEAR( fabsf( vectors.col[2].x ), 1.0f, 1e-6f );
	EXPECT_NEAR( vectors.Determinant(), 1.0f, 1e-6f );
}

TEST( MatrixTransformsTests, ATurnedStretchGivesBackItsTurnAndStretch )
{
	const Matrix33 turn = GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 30.0f, -50.0f, 70.0f ) ) );
	const Matrix33 stretch( Vec3( 5.0f, 0.0f, 0.0f ), Vec3( 0.0f, 2.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ) );
	Matrix33       vectors;
	Vec3           values;
	GetEigenDecomposition( turn * stretch * Transpose( turn ), vectors, values );

	EXPECT_TRUE( IsClose( values, Vec3( 5.0f, 2.0f, 1.0f ), 1e-5f ) );
	for( int i = 0; i < 3; ++i )
	{
		EXPECT_NEAR( fabsf( vectors.col[i].Dot( turn.col[i] ) ), 1.0f, 1e-5f ) << i;
	}
	EXPECT_NEAR( vectors.Determinant(), 1.0f, 1e-5f );
}

TEST( MatrixTransformsTests, TheMatrixOnlyStretchesItsEigenvectors )
{
	const Matrix33 symmetric( Vec3( 4.0f, 1.0f, -2.0f ), Vec3( 1.0f, 3.0f, 0.5f ), Vec3( -2.0f, 0.5f, 1.0f ) );
	Matrix33       vectors;
	Vec3           values;
	GetEigenDecomposition( symmetric, vectors, values );

	for( int i = 0; i < 3; ++i )
	{
		EXPECT_TRUE( IsClose( symmetric * vectors[i], vectors[i] * Scalar( values[i] ), 1e-4f ) ) << i;
		EXPECT_NEAR( vectors.col[i].Length(), 1.0f, 1e-5f ) << i;
	}
	EXPECT_GE( values.x, values.y );
	EXPECT_GE( values.y, values.z );
	EXPECT_NEAR( vectors.col[0].Dot( vectors.col[1] ), 0.0f, 1e-5f );
	EXPECT_NEAR( vectors.Determinant(), 1.0f, 1e-5f );
}

TEST( MatrixTransformsTests, RepeatedEigenvaluesStillGiveAxesAtRightAngles )
{
	// Note: Only the third direction is unique. Any two directions at right angles to it are right for the repeated value
	const Matrix33 turn = GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ) );
	const Matrix33 stretch( Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 2.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ) );
	Matrix33       vectors;
	Vec3           values;
	GetEigenDecomposition( turn * stretch * Transpose( turn ), vectors, values );

	EXPECT_TRUE( IsClose( values, Vec3( 2.0f, 2.0f, 1.0f ), 1e-5f ) );
	EXPECT_NEAR( fabsf( vectors.col[2].Dot( turn.col[2] ) ), 1.0f, 1e-5f );
	EXPECT_NEAR( vectors.col[0].Dot( vectors.col[1] ), 0.0f, 1e-5f );
	EXPECT_NEAR( vectors.Determinant(), 1.0f, 1e-5f );

	// Note: Without any spread, the vectors are the world's axes
	GetEigenDecomposition( Matrix33( Vec3::V_Zero, Vec3::V_Zero, Vec3::V_Zero ), vectors, values );
	EXPECT_TRUE( values == Vec3::V_Zero );
	EXPECT_TRUE( IsClose( Matrix44( vectors ), Matrix44(), 0.0f ) );
}
