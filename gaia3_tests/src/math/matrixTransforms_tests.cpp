#include "testHelpers.h"

#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/transform.h>
#include <math/vectorTransforms.h>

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
	const Matrix44  matrix = GetMatrix44FromTransform( transform );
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
	const Quat rotation = GetTransformFromMatrix44( MakeEulerRotation( Vec3( 10.0f, 20.0f, 30.0f ), EulerOrder::ZYX ) ).rotation;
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
	const Matrix44 space = GetMatrix44FromTransform( Transform( Vec3( 5.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ) );
	const Vec3     moved = TransformPoint( TransformInSpace( MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ), space ), Vec3::V_Zero );
	EXPECT_TRUE( IsClose( moved, Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( space, moved ), Vec3( 5.0f, 2.0f, 0.0f ), 1e-5f ) );
}

TEST( MatrixTransformsTests, ATransformRotatesAroundItsPivot )
{
	// Note: A quarter turn around Y about 1, 0, 0 takes 2, 0, 0 to 1, 0, -1
	const Matrix44 start   = MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) );
	const Matrix44 current = start * MakeEulerRotation( Vec3( 0.0f, 90.0f, 0.0f ), EulerOrder::XYZ );
	const Matrix44 move    = TransformInSpace( current * Inverse( start ), Matrix44() );
	EXPECT_TRUE( IsClose( TransformPoint( move, Vec3( 2.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( move, Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( MatrixTransformsTests, NormalsStayAtRightAnglesUnderStretching )
{
	// Note: Stretched along X, a slope's normal leans toward Y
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
	// Note: Turned then stretched the matrix isn't symmetric, so a missing transpose would tilt the normals
	const Matrix44 matrix = MakeScale( Vec3( 3.0f, 1.0f, 0.5f ) ) * MakeEulerRotation( Vec3( 30.0f, 45.0f, 10.0f ), EulerOrder::XYZ );
	Matrix33       normalMatrix;
	ASSERT_TRUE( GetNormalMatrix( matrix, normalMatrix ) );

	const Vec3 normal( 1.0f, 2.0f, 3.0f );
	for( const Vec3& along : { Vec3( 2.0f, -1.0f, 0.0f ), Vec3( 3.0f, 0.0f, -1.0f ), Vec3( 0.0f, 3.0f, -2.0f ) } )
	{
		EXPECT_NEAR( Dot( TransformDirection( matrix, along ), normalMatrix * normal ), 0.0f, 1e-5f );
	}
}

TEST( MatrixTransformsTests, AnIdentityMatrixGivesTheIdentityQuaternion )
{
	Matrix33 identity;
	identity.SetRow( 0, Vec3( 1.0f, 0.0f, 0.0f ) );
	identity.SetRow( 1, Vec3( 0.0f, 1.0f, 0.0f ) );
	identity.SetRow( 2, Vec3( 0.0f, 0.0f, 1.0f ) );

	const Quat q = GetQuatFromMatrix33( identity );

	EXPECT_NEAR( q.x, 0.0f, 1e-5f );
	EXPECT_NEAR( q.y, 0.0f, 1e-5f );
	EXPECT_NEAR( q.z, 0.0f, 1e-5f );
	EXPECT_NEAR( q.w, 1.0f, 1e-5f );
	EXPECT_NEAR( q.LengthSq(), 1.0f, 1e-5f );
}

TEST( MatrixTransformsTests, AQuaternionComesBackFromItsMatrixInEveryBranch )
{
	const Quat rotations[] = {
	    Quat( 0.1f, 0.2f, 0.3f, 0.9f ),
	    Quat( 0.99f, 0.05f, 0.1f, 0.05f ),
	    Quat( 0.05f, 0.99f, 0.1f, 0.05f ),
	    Quat( 0.05f, 0.1f, 0.99f, 0.05f ),
	};

	const Vec3 v( 1.0f, -2.0f, 3.0f );
	for( const Quat& rotation : rotations )
	{
		const Quat     expected = Normalize( rotation );
		const Quat     result   = GetQuatFromMatrix33( GetMatrix33FromQuat( expected ) );

		EXPECT_NEAR( result.LengthSq(), 1.0f, 1e-5f );
		EXPECT_TRUE( IsClose( result.Rotate( v ), expected.Rotate( v ), 1e-4f ) );
	}
}

TEST( MatrixTransformsTests, HalfTurnMatricesGiveTheirQuaternion )
{
	Matrix33 aroundX;
	aroundX.SetRow( 1, Vec3( 0.0f, -1.0f, 0.0f ) );
	aroundX.SetRow( 2, Vec3( 0.0f, 0.0f, -1.0f ) );

	Matrix33 aroundY;
	aroundY.SetRow( 0, Vec3( -1.0f, 0.0f, 0.0f ) );
	aroundY.SetRow( 2, Vec3( 0.0f, 0.0f, -1.0f ) );

	Matrix33 aroundZ;
	aroundZ.SetRow( 0, Vec3( -1.0f, 0.0f, 0.0f ) );
	aroundZ.SetRow( 1, Vec3( 0.0f, -1.0f, 0.0f ) );

	EXPECT_NEAR( fabsf( GetQuatFromMatrix33( aroundX ).x ), 1.0f, 1e-5f );
	EXPECT_NEAR( fabsf( GetQuatFromMatrix33( aroundY ).y ), 1.0f, 1e-5f );
	EXPECT_NEAR( fabsf( GetQuatFromMatrix33( aroundZ ).z ), 1.0f, 1e-5f );
}

TEST( MatrixTransformsTests, AQuaternionsMatrixTurnsLikeIt )
{
	const Vec3 v( 1.0f, -2.0f, 3.0f );
	for( const Vec3& degrees : { Vec3( 90.0f, 0.0f, 0.0f ), Vec3( 0.0f, 90.0f, 0.0f ), Vec3( 10.0f, 20.0f, 30.0f ), Vec3( -150.0f, 70.0f, 200.0f ) } )
	{
		const Quat     rotation = QuatFromEuler( degrees );
		const Matrix33 matrix   = GetMatrix33FromQuat( rotation );
		EXPECT_TRUE( IsClose( matrix * v, rotation.Rotate( v ), 1e-5f ) ) << degrees.x << " " << degrees.y << " " << degrees.z;
		EXPECT_NEAR( matrix.Determinant(), 1.0f, 1e-5f );
		EXPECT_TRUE( IsClose( Matrix44( matrix ), MakeRotation( rotation ), 0.0f ) );
	}

	// Note: A quaternion that isn't unit length still gives a rotation
	EXPECT_TRUE( IsClose( Matrix44( GetMatrix33FromQuat( Quat( 0.0f, 0.0f, 0.0f, 3.0f ) ) ), Matrix44(), 1e-6f ) );
}
