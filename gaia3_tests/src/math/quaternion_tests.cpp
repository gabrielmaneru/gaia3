#include "testAsserts.h"

#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternion.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/scaledTransform.h>
#include <core/math/vectorTransforms.h>

#include <cmath>
#include <math.h>

TEST( QuatTests, UnaryMinus )
{
	const Quat q( 1.0f, -2.0f, 3.0f, -4.0f );
	const Quat n = -q;

	EXPECT_FLOAT_EQ( n.x, -1.0f );
	EXPECT_FLOAT_EQ( n.y, 2.0f );
	EXPECT_FLOAT_EQ( n.z, -3.0f );
	EXPECT_FLOAT_EQ( n.w, 4.0f );
}

TEST( QuatTests, MultiplyAndMultiplyAssignMatch )
{
	const Quat a( 0.25f, -0.5f, 0.75f, 1.0f );
	const Quat b( -1.0f, 2.0f, -3.0f, 0.5f );

	const Quat product = a * b;

	Quat assigned = a;
	assigned *= b;

	EXPECT_FLOAT_EQ( product.x, assigned.x );
	EXPECT_FLOAT_EQ( product.y, assigned.y );
	EXPECT_FLOAT_EQ( product.z, assigned.z );
	EXPECT_FLOAT_EQ( product.w, assigned.w );
}

TEST( QuatTests, ScalarMultiplyAndMultiplyAssignMatch )
{
	const Quat q( 1.0f, -2.0f, 3.5f, 4.0f );

	const Quat scaled = q * Scalar( 2.0f );
	EXPECT_FLOAT_EQ( scaled.x, 2.0f );
	EXPECT_FLOAT_EQ( scaled.y, -4.0f );
	EXPECT_FLOAT_EQ( scaled.z, 7.0f );
	EXPECT_FLOAT_EQ( scaled.w, 8.0f );

	Quat assigned = q;
	assigned *= Scalar( 2.0f );
	EXPECT_FLOAT_EQ( assigned.x, scaled.x );
	EXPECT_FLOAT_EQ( assigned.y, scaled.y );
	EXPECT_FLOAT_EQ( assigned.z, scaled.z );
	EXPECT_FLOAT_EQ( assigned.w, scaled.w );
}

TEST( QuatTests, LengthSqAndNormalizeInPlaceOrAsACopy )
{
	Quat q( 1.0f, 2.0f, 2.0f, 2.0f );
	EXPECT_FLOAT_EQ( q.LengthSq(), 13.0f );

	const Quat copy       = q;
	const Quat normalized = Normalize( q );
	EXPECT_NEAR( normalized.LengthSq(), 1.0f, 1e-5f );

	EXPECT_FLOAT_EQ( q.x, copy.x );
	EXPECT_FLOAT_EQ( q.y, copy.y );
	EXPECT_FLOAT_EQ( q.z, copy.z );
	EXPECT_FLOAT_EQ( q.w, copy.w );

	q.Normalize();
	EXPECT_NEAR( q.LengthSq(), 1.0f, 1e-5f );
}

TEST( QuatTests, NormalizingAZeroQuaternionAsserts )
{
	ExpectAsserts expected( 2 );
	Quat          zero = Quat::V_Zero;
	zero.Normalize();
	Normalize( Quat::V_Zero );
}

TEST( QuatTransformsTests, DotComputesExpectedValue )
{
	const Quat a( 1.0f, 2.0f, 3.0f, 4.0f );
	const Quat b( 0.5f, -1.0f, 1.5f, 2.0f );

	EXPECT_FLOAT_EQ( Dot( a, b ), 11.0f );
}

TEST( QuatTests, RotateVec3AndVec4PreserveExpectedComponents )
{
	const float sinHalf = 0.70710678f;
	const float cosHalf = 0.70710678f;
	const Quat  q( 0.0f, sinHalf, 0.0f, cosHalf );

	const Vec3 rotatedVec3 = q.Rotate( Vec3::V_Front );
	EXPECT_NEAR( rotatedVec3.x, -1.0f, 1e-5f );
	EXPECT_NEAR( rotatedVec3.y, 0.0f, 1e-5f );
	EXPECT_NEAR( rotatedVec3.z, 0.0f, 1e-5f );

	const Vec4 rotatedVec4 = q.Rotate( Vec4( 1.0f, 0.0f, 0.0f, 3.0f ) );
	EXPECT_NEAR( rotatedVec4.x, 0.0f, 1e-5f );
	EXPECT_NEAR( rotatedVec4.y, 0.0f, 1e-5f );
	EXPECT_NEAR( rotatedVec4.z, -1.0f, 1e-5f );
	EXPECT_FLOAT_EQ( rotatedVec4.w, 3.0f );
}

TEST( QuatTransformsTests, MakeLookAtQuatMatchesMatrixLookAtOrientation )
{
	const Vec3 forward( 0.3f, 0.4f, 0.8f );
	const Vec3 up( 0.0f, 1.0f, 0.2f );

	const Quat lookAtQuat = MakeLookAtQuat( forward, up );
	const Quat fromMatrix = GetQuatFromMatrix33( MakeLookAtMatrix33( forward, up ) );

	EXPECT_NEAR( lookAtQuat.LengthSq(), 1.0f, 1e-5f );
	EXPECT_NEAR( fromMatrix.LengthSq(), 1.0f, 1e-5f );
	EXPECT_NEAR( fabsf( Dot( lookAtQuat, fromMatrix ) ), 1.0f, 1e-5f );
}

TEST( QuatTransformsTests, MakeLookAtQuatPointsTheFrontAxisAtTheTarget )
{
	const Vec3 directions[] = {
	    Vec3( 0.0f, 0.0f, 1.0f ),
	    Vec3( 1.0f, 0.0f, 0.0f ),
	    Vec3( 0.5f, 0.0f, 0.866f ),
	    Vec3( 0.3f, 0.4f, 0.8f ),
	    Vec3( -0.5f, 0.6f, -0.5f ),
	};

	for( const Vec3& direction : directions )
	{
		const Vec3 expected = Normalize( direction );

		EXPECT_TRUE( IsClose( MakeLookAtQuat( expected, Vec3::V_Up ).Rotate( Vec3::V_Front ), expected, 1e-4f ) );
	}
}

TEST( QuatTransformsTests, MakeLookAtQuatKeepsTheHorizonLevel )
{
	const Quat rotation = MakeLookAtQuat( Normalize( Vec3( 0.3f, 0.4f, 0.8f ) ), Vec3::V_Up );

	EXPECT_NEAR( rotation.Rotate( Vec3::V_Right ).y, 0.0f, 1e-4f );
}

TEST( QuatTests, InverseCancelsRotation )
{
	const Quat q  = Normalize( Quat( 0.1f, 0.2f, 0.3f, 0.9f ) );
	const Quat id = q * q.Inverse();
	const Vec3 v( 1.0f, -2.0f, 3.0f );

	EXPECT_NEAR( id.x, 0.0f, 1e-5f );
	EXPECT_NEAR( id.y, 0.0f, 1e-5f );
	EXPECT_NEAR( id.z, 0.0f, 1e-5f );
	EXPECT_NEAR( id.w, 1.0f, 1e-5f );
	EXPECT_TRUE( IsClose( q.Inverse().Rotate( q.Rotate( v ) ), v, 1e-4f ) );
}

TEST( QuatTests, MultiplyByIdentityPreservesRotation )
{
	const Quat q = Normalize( Quat( 0.1f, 0.2f, 0.3f, 0.9f ) );

	const Quat left  = Quat::V_Identity * q;
	const Quat right = q * Quat::V_Identity;

	EXPECT_FLOAT_EQ( left.x, q.x );
	EXPECT_FLOAT_EQ( left.w, q.w );
	EXPECT_FLOAT_EQ( right.x, q.x );
	EXPECT_FLOAT_EQ( right.w, q.w );
}

TEST( QuatTests, ProductAppliesRightRotationFirst )
{
	const Quat a = Normalize( Quat( 0.1f, 0.2f, 0.3f, 0.9f ) );
	const Quat b = Normalize( Quat( 0.5f, 0.0f, 0.0f, 0.6f ) );
	const Vec3 v( 1.0f, 2.0f, 3.0f );

	EXPECT_TRUE( IsClose( ( a * b ).Rotate( v ), a.Rotate( b.Rotate( v ) ), 1e-4f ) );
}

TEST( QuatTests, AQuaternionTooShortToBeARotationNormalizesToTheIdentity )
{
	EXPECT_TRUE( NormalizeSafe( Quat( 0.0f, 0.0f, 0.0f, 2.0f ) ) == Quat::V_Identity );
	EXPECT_TRUE( NormalizeSafe( Quat::V_Zero ) == Quat::V_Identity );
	EXPECT_TRUE( NormalizeSafe( Quat::V_Zero, Quat::V_Zero ) == Quat::V_Zero );
}

TEST( QuatTransformsTests, LerpTakesTheShorterWayAround )
{
	const Quat from = GetQuatFromEuler( Vec3( 0.0f, 10.0f, 0.0f ) );
	const Quat to   = GetQuatFromEuler( Vec3( 0.0f, 50.0f, 0.0f ) );
	const Quat half = GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) );
	EXPECT_NEAR( Lerp( from, to, 0.0f ).Dot( from ), 1.0f, 1e-6f );
	EXPECT_NEAR( Lerp( from, to, 1.0f ).Dot( to ), 1.0f, 1e-6f );
	EXPECT_NEAR( Lerp( from, to, 0.5f ).Dot( half ), 1.0f, 1e-6f );
	EXPECT_NEAR( Lerp( from, -to, 0.5f ).Dot( half ), 1.0f, 1e-6f );
}
