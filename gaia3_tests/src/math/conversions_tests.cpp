#include <core/math/conversions.h>

#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>

#include <gtest/gtest.h>

#include <cmath>

TEST( ConversionsTests, RotationOrdersTurnTheirFirstAxisFirst )
{
	// Note: XYZ takes Y to Z and then Z to X. ZYX leaves Y in place and then takes it to Z
	const Vec3 degrees( 90.0f, 90.0f, 0.0f );
	EXPECT_TRUE( IsClose( TransformPoint( GetMatrix44FromEuler( degrees, EulerOrder::XYZ ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( GetMatrix44FromEuler( degrees, EulerOrder::ZYX ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( ConversionsTests, EulerAnglesComeBackInEveryRotationOrder )
{
	// Note: With a quarter turn in the middle, many angles give the same rotation, so this compares the matrices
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

			const Matrix44 rotation = GetMatrix44FromEuler( Vec3( values[0], values[1], values[2] ), order );
			const Vec3     found    = GetEulerFromMatrix44( rotation, order );
			EXPECT_TRUE( IsClose( GetMatrix44FromEuler( found, order ), rotation, 1e-4f ) ) << "order " << index << " turns " << turn[0] << ", " << turn[1] << ", " << turn[2];
		}
	}
}

TEST( ConversionsTests, AQuaternionGivesTheSameEulerAnglesAsItsMatrix )
{
	const Quat rotation = GetScaledTransformFromMatrix44( GetMatrix44FromEuler( Vec3( 10.0f, 20.0f, 30.0f ), EulerOrder::ZYX ) ).rotation;
	EXPECT_TRUE( IsClose( GetEulerFromQuat( rotation, EulerOrder::ZYX ), Vec3( 10.0f, 20.0f, 30.0f ), 1e-3f ) );
}

TEST( ConversionsTests, AnIdentityMatrixGivesTheIdentityQuaternion )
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

TEST( ConversionsTests, AQuaternionComesBackFromItsMatrixInEveryBranch )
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
		const Quat expected = Normalize( rotation );
		const Quat result   = GetQuatFromMatrix33( GetMatrix33FromQuat( expected ) );

		EXPECT_NEAR( result.LengthSq(), 1.0f, 1e-5f );
		EXPECT_TRUE( IsClose( result.Rotate( v ), expected.Rotate( v ), 1e-4f ) );
	}
}

TEST( ConversionsTests, HalfTurnMatricesGiveTheirQuaternion )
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

TEST( ConversionsTests, AQuaternionsMatrixTurnsLikeIt )
{
	const Vec3 v( 1.0f, -2.0f, 3.0f );
	for( const Vec3& degrees : { Vec3( 90.0f, 0.0f, 0.0f ), Vec3( 0.0f, 90.0f, 0.0f ), Vec3( 10.0f, 20.0f, 30.0f ), Vec3( -150.0f, 70.0f, 200.0f ) } )
	{
		const Quat     rotation = GetQuatFromEuler( degrees );
		const Matrix33 matrix   = GetMatrix33FromQuat( rotation );
		EXPECT_TRUE( IsClose( matrix * v, rotation.Rotate( v ), 1e-5f ) ) << degrees.x << " " << degrees.y << " " << degrees.z;
		EXPECT_NEAR( matrix.Determinant(), 1.0f, 1e-5f );
		EXPECT_TRUE( IsClose( Matrix44( matrix ), MakeRotation( rotation ), 0.0f ) );
	}

	// Note: A quaternion whose length isn't 1 also gives a rotation
	EXPECT_TRUE( IsClose( Matrix44( GetMatrix33FromQuat( Quat( 0.0f, 0.0f, 0.0f, 3.0f ) ) ), Matrix44(), 1e-6f ) );
}

TEST( ConversionsTests, GetQuatFromEulerRotatesAroundEachAxis )
{
	const Vec3 v( 0.0f, 0.0f, 1.0f );

	EXPECT_TRUE( IsClose( GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ).Rotate( v ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetQuatFromEuler( Vec3( 90.0f, 0.0f, 0.0f ) ).Rotate( v ), Vec3( 0.0f, -1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ).Rotate( Vec3::V_Right ), Vec3::V_Up, 1e-5f ) );
}

TEST( ConversionsTests, ZeroEulerIsIdentity )
{
	const Quat q = GetQuatFromEuler( Vec3::V_Zero );

	EXPECT_NEAR( q.w, 1.0f, 1e-6f );
	EXPECT_TRUE( IsClose( GetEulerFromQuat( Quat::V_Identity ), Vec3::V_Zero, 1e-5f ) );
}

TEST( ConversionsTests, EulerFromIdentityHasNoNegativeZero )
{
	EXPECT_FALSE( std::signbit( GetEulerFromQuat( Quat::V_Identity ).x ) );
}

TEST( ConversionsTests, EulerAnglesRoundTrip )
{
	const Vec3 angles[] = {
	    Vec3( 10.0f, 20.0f, 30.0f ),
	    Vec3( -45.0f, 120.0f, 60.0f ),
	    Vec3( 80.0f, -170.0f, -30.0f ),
	    Vec3( 0.0f, 90.0f, 0.0f ),
	};

	for( const Vec3& expected : angles )
	{
		EXPECT_TRUE( IsClose( GetEulerFromQuat( GetQuatFromEuler( expected ) ), expected, 1e-2f ) );
	}
}

TEST( ConversionsTests, EulerConversionKeepsTheRotationStraightUp )
{
	const Vec3 v( 1.0f, 2.0f, 3.0f );

	const Quat original = GetQuatFromEuler( Vec3( 90.0f, 30.0f, 40.0f ) );
	const Quat restored = GetQuatFromEuler( GetEulerFromQuat( original ) );

	EXPECT_TRUE( IsClose( restored.Rotate( v ), original.Rotate( v ), 1e-3f ) );
}

TEST( ConversionsTests, GetQuatFromRotationVectorTurnsByItsLength )
{
	const Quat rotation = GetQuatFromRotationVector( Vec3( 0.0f, ToRadians( 70.0f ), 0.0f ) );
	const Quat expected = GetQuatFromEuler( Vec3( 0.0f, 70.0f, 0.0f ) );
	EXPECT_NEAR( rotation.Dot( expected ), 1.0f, 1e-6f );

	EXPECT_TRUE( GetQuatFromRotationVector( Vec3::V_Zero ) == Quat::V_Identity );
	EXPECT_NEAR( GetQuatFromRotationVector( Vec3( 1e-8f, 0.0f, 0.0f ) ).LengthSq(), 1.0f, 1e-6f );
}

TEST( ConversionsTests, GetMatrix44FromScaledTransformBuildsExpectedTRSForIdentityRotation )
{
	const ScaledTransform t( Vec3( 5.0f, 6.0f, 7.0f ), Quat::V_Identity, Vec3( 2.0f, 3.0f, 4.0f ) );
	const Matrix44        m = GetMatrix44FromScaledTransform( t );

	EXPECT_FLOAT_EQ( m.m00, 2.0f );
	EXPECT_FLOAT_EQ( m.m01, 0.0f );
	EXPECT_FLOAT_EQ( m.m02, 0.0f );
	EXPECT_FLOAT_EQ( m.m03, 5.0f );

	EXPECT_FLOAT_EQ( m.m10, 0.0f );
	EXPECT_FLOAT_EQ( m.m11, 3.0f );
	EXPECT_FLOAT_EQ( m.m12, 0.0f );
	EXPECT_FLOAT_EQ( m.m13, 6.0f );

	EXPECT_FLOAT_EQ( m.m20, 0.0f );
	EXPECT_FLOAT_EQ( m.m21, 0.0f );
	EXPECT_FLOAT_EQ( m.m22, 4.0f );
	EXPECT_FLOAT_EQ( m.m23, 7.0f );

	EXPECT_FLOAT_EQ( m.m30, 0.0f );
	EXPECT_FLOAT_EQ( m.m31, 0.0f );
	EXPECT_FLOAT_EQ( m.m32, 0.0f );
	EXPECT_FLOAT_EQ( m.m33, 1.0f );
}

TEST( ConversionsTests, GetMatrix44FromScaledTransformBuildsExpectedRotationBasis )
{
	const float           sinHalf = 0.70710678f;
	const float           cosHalf = 0.70710678f;
	const ScaledTransform t( Vec3::V_Zero, Quat( 0.0f, sinHalf, 0.0f, cosHalf ), Vec3::V_One );

	const Matrix44 m = GetMatrix44FromScaledTransform( t );

	EXPECT_NEAR( m.m00, 0.0f, 1e-5f );
	EXPECT_NEAR( m.m01, 0.0f, 1e-5f );
	EXPECT_NEAR( m.m02, 1.0f, 1e-5f );

	EXPECT_NEAR( m.m10, 0.0f, 1e-5f );
	EXPECT_NEAR( m.m11, 1.0f, 1e-5f );
	EXPECT_NEAR( m.m12, 0.0f, 1e-5f );

	EXPECT_NEAR( m.m20, -1.0f, 1e-5f );
	EXPECT_NEAR( m.m21, 0.0f, 1e-5f );
	EXPECT_NEAR( m.m22, 0.0f, 1e-5f );
}

TEST( ConversionsTests, GetMatrix44FromScaledTransformNormalizesInputQuaternion )
{
	const float           sinHalf = 0.70710678f;
	const float           cosHalf = 0.70710678f;
	const Quat            nonUnit( 0.0f, sinHalf * 2.0f, 0.0f, cosHalf * 2.0f );
	const ScaledTransform t( Vec3::V_Zero, nonUnit, Vec3::V_One );

	const Matrix44 m = GetMatrix44FromScaledTransform( t );

	EXPECT_NEAR( m.m00, 0.0f, 1e-5f );
	EXPECT_NEAR( m.m20, -1.0f, 1e-5f );
	EXPECT_NEAR( m.m02, 1.0f, 1e-5f );
	EXPECT_NEAR( m.m22, 0.0f, 1e-5f );
}

TEST( ConversionsTests, AMatrixSplitsIntoPositionRotationAndScale )
{
	const Quat     rotation = GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) );
	const Matrix44 matrix   = MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) * MakeRotation( rotation ) * MakeScale( Vec3( 2.0f, 3.0f, 4.0f ) );

	const ScaledTransform split = GetScaledTransformFromMatrix44( matrix );
	EXPECT_TRUE( IsClose( split.position, Vec3( 1.0f, 2.0f, 3.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( split.scale, Vec3( 2.0f, 3.0f, 4.0f ), 1e-5f ) );
	EXPECT_NEAR( fabsf( Dot( split.rotation, rotation ) ), 1.0f, 1e-5f );
	EXPECT_TRUE( IsClose( GetMatrix44FromScaledTransform( split ), matrix, 1e-5f ) );
}

TEST( ConversionsTests, AMirroringMatrixFlipsTheXScale )
{
	// Note: For a mirror along any axis, the X scale is negative and the rotation makes up for the rest
	const Quat rotation = GetQuatFromEuler( Vec3( 0.0f, 40.0f, 0.0f ) );
	for( const Vec3& scale : { Vec3( -2.0f, 3.0f, 4.0f ), Vec3( 2.0f, -3.0f, 4.0f ), Vec3( 2.0f, 3.0f, -4.0f ) } )
	{
		const Matrix44        matrix = MakeRotation( rotation ) * MakeScale( scale );
		const ScaledTransform split  = GetScaledTransformFromMatrix44( matrix );
		EXPECT_LT( split.scale.x, 0.0f );
		EXPECT_GT( split.scale.y, 0.0f );
		EXPECT_GT( split.scale.z, 0.0f );
		EXPECT_TRUE( IsClose( GetMatrix44FromScaledTransform( split ), matrix, 1e-5f ) );
	}
}

TEST( ConversionsTests, AQuaternionAndAMatrixTurnTheSameInEveryOrder )
{
	const Vec3 degrees( 25.0f, -110.0f, 70.0f );
	for( int index = 0; index < 6; ++index )
	{
		const EulerOrder order = static_cast<EulerOrder>( index );
		EXPECT_TRUE( IsClose( MakeRotation( GetQuatFromEuler( degrees, order ) ), GetMatrix44FromEuler( degrees, order ), 1e-5f ) ) << index;
	}
}

TEST( ConversionsTests, EulerAnglesTurnAroundZThenXThenYByDefault )
{
	// Note: Z takes X to Y, X takes that to Z, and Y takes that back to X
	const Vec3 quarters( 90.0f, 90.0f, 90.0f );
	EXPECT_TRUE( IsClose( GetQuatFromEuler( quarters ).Rotate( Vec3::V_Right ), Vec3::V_Right, 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( GetMatrix44FromEuler( quarters ), Vec3::V_Right ), Vec3::V_Right, 1e-5f ) );
}

TEST( ConversionsTests, EulerAnglesStayAccurateNearlyStraightUp )
{
	const Vec3 degrees( 89.5f, 30.0f, 40.0f );
	const Quat rotation = GetQuatFromEuler( degrees );
	const Vec3 euler    = GetEulerFromQuat( rotation );
	EXPECT_TRUE( IsClose( GetMatrix44FromEuler( euler ), MakeRotation( rotation ), 1e-3f ) );
	EXPECT_TRUE( IsClose( euler, degrees, 0.1f ) );
}

TEST( ConversionsTests, AMatrix33KeepsAMatrix44sRotationAndScale )
{
	const Matrix44 matrix = MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) * GetMatrix44FromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ) * MakeScale( Vec3( 2.0f, 3.0f, 4.0f ) );
	const Matrix33 linear( matrix );
	for( int i = 0; i < 3; ++i )
	{
		EXPECT_TRUE( linear[i] == Vec3( matrix[i] ) ) << i;
	}
}
