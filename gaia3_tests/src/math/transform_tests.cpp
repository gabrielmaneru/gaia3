#include "testAsserts.h"

#include <gtest/gtest.h>

#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/transform.h>

#include <math.h>

TEST( TransformTests, MultiplyWithIdentityPreservesValues )
{
	const Transform t( Vec3( 1.0f, 2.0f, 3.0f ), Quat( 0.0f, 0.0f, 0.0f, 1.0f ), Vec3( 2.0f, 3.0f, 4.0f ) );
	const Transform r = t * Transform::V_Identity;

	EXPECT_FLOAT_EQ( r.position.x, t.position.x );
	EXPECT_FLOAT_EQ( r.position.y, t.position.y );
	EXPECT_FLOAT_EQ( r.position.z, t.position.z );
	EXPECT_FLOAT_EQ( r.rotation.x, t.rotation.x );
	EXPECT_FLOAT_EQ( r.rotation.y, t.rotation.y );
	EXPECT_FLOAT_EQ( r.rotation.z, t.rotation.z );
	EXPECT_FLOAT_EQ( r.rotation.w, t.rotation.w );
	EXPECT_FLOAT_EQ( r.scale.x, t.scale.x );
	EXPECT_FLOAT_EQ( r.scale.y, t.scale.y );
	EXPECT_FLOAT_EQ( r.scale.z, t.scale.z );
}

TEST( TransformTests, MultiplyOperatorDoesNotMutateLeftOperand )
{
	const Transform lhs( Vec3( 1.0f, 2.0f, 3.0f ), Quat::V_Identity, Vec3( 2.0f, 2.0f, 2.0f ) );
	const Transform rhs( Vec3( 4.0f, 5.0f, 6.0f ), Quat::V_Identity, Vec3( 3.0f, 3.0f, 3.0f ) );

	const Transform result = lhs * rhs;

	EXPECT_FLOAT_EQ( lhs.position.x, 1.0f );
	EXPECT_FLOAT_EQ( lhs.position.y, 2.0f );
	EXPECT_FLOAT_EQ( lhs.position.z, 3.0f );
	EXPECT_NE( result.position.x, lhs.position.x );
}

TEST( TransformTests, MultiplyComposesTranslationRotationAndScale )
{
	Transform       parent( Vec3( 1.0f, 2.0f, 3.0f ), Quat::V_Identity, Vec3( 2.0f, 3.0f, 4.0f ) );
	const Transform child( Vec3( 5.0f, 6.0f, 7.0f ), Quat::V_Identity, Vec3( 0.5f, 2.0f, 1.0f ) );

	parent *= child;

	EXPECT_FLOAT_EQ( parent.position.x, 11.0f );
	EXPECT_FLOAT_EQ( parent.position.y, 20.0f );
	EXPECT_FLOAT_EQ( parent.position.z, 31.0f );
	EXPECT_FLOAT_EQ( parent.rotation.x, 0.0f );
	EXPECT_FLOAT_EQ( parent.rotation.y, 0.0f );
	EXPECT_FLOAT_EQ( parent.rotation.z, 0.0f );
	EXPECT_FLOAT_EQ( parent.rotation.w, 1.0f );
	EXPECT_FLOAT_EQ( parent.scale.x, 1.0f );
	EXPECT_FLOAT_EQ( parent.scale.y, 6.0f );
	EXPECT_FLOAT_EQ( parent.scale.z, 4.0f );
}

TEST( TransformTests, GetMatrix44FromTransformBuildsExpectedTRSForIdentityRotation )
{
	const Transform t( Vec3( 5.0f, 6.0f, 7.0f ), Quat::V_Identity, Vec3( 2.0f, 3.0f, 4.0f ) );
	const Matrix44  m = GetMatrix44FromTransform( t );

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

TEST( TransformTests, GetMatrix44FromTransformBuildsExpectedRotationBasis )
{
	const float     sinHalf = 0.70710678f;
	const float     cosHalf = 0.70710678f;
	const Transform t( Vec3::V_Zero, Quat( 0.0f, sinHalf, 0.0f, cosHalf ), Vec3::V_One );

	const Matrix44 m = GetMatrix44FromTransform( t );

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

TEST( TransformTests, GetMatrix44FromTransformNormalizesInputQuaternion )
{
	const float     sinHalf = 0.70710678f;
	const float     cosHalf = 0.70710678f;
	const Quat      nonUnit( 0.0f, sinHalf * 2.0f, 0.0f, cosHalf * 2.0f );
	const Transform t( Vec3::V_Zero, nonUnit, Vec3::V_One );

	const Matrix44 m = GetMatrix44FromTransform( t );

	EXPECT_NEAR( m.m00, 0.0f, 1e-5f );
	EXPECT_NEAR( m.m20, -1.0f, 1e-5f );
	EXPECT_NEAR( m.m02, 1.0f, 1e-5f );
	EXPECT_NEAR( m.m22, 0.0f, 1e-5f );
}

TEST( TransformTests, AZeroScaleIsNotInvertibleAndAssertsWhenInverted )
{
	const Transform zeroScale( Vec3( 1.0f, 2.0f, 3.0f ), Quat::V_Identity, Vec3( 0.0f, 1.0f, 1.0f ) );
	EXPECT_FALSE( zeroScale.IsInvertible() );
	EXPECT_TRUE( Transform().IsInvertible() );

	ExpectAsserts expected( 1 );
	Inverse( zeroScale );
}

TEST( TransformTests, InverseComposedWithOriginalProducesIdentityForIdentityRotation )
{
	const Transform t( Vec3( 11.0f, -3.0f, 5.0f ), Quat::V_Identity, Vec3( 2.0f, 4.0f, 0.5f ) );
	const Transform inv   = Inverse( t );
	const Transform left  = t * inv;
	const Transform right = inv * t;

	EXPECT_NEAR( left.position.x, 0.0f, 1e-5f );
	EXPECT_NEAR( left.position.y, 0.0f, 1e-5f );
	EXPECT_NEAR( left.position.z, 0.0f, 1e-5f );
	EXPECT_NEAR( left.rotation.x, 0.0f, 1e-5f );
	EXPECT_NEAR( left.rotation.y, 0.0f, 1e-5f );
	EXPECT_NEAR( left.rotation.z, 0.0f, 1e-5f );
	EXPECT_NEAR( left.rotation.w, 1.0f, 1e-5f );
	EXPECT_NEAR( left.scale.x, 1.0f, 1e-5f );
	EXPECT_NEAR( left.scale.y, 1.0f, 1e-5f );
	EXPECT_NEAR( left.scale.z, 1.0f, 1e-5f );

	EXPECT_NEAR( right.position.x, 0.0f, 1e-5f );
	EXPECT_NEAR( right.position.y, 0.0f, 1e-5f );
	EXPECT_NEAR( right.position.z, 0.0f, 1e-5f );
	EXPECT_NEAR( right.rotation.x, 0.0f, 1e-5f );
	EXPECT_NEAR( right.rotation.y, 0.0f, 1e-5f );
	EXPECT_NEAR( right.rotation.z, 0.0f, 1e-5f );
	EXPECT_NEAR( right.rotation.w, 1.0f, 1e-5f );
	EXPECT_NEAR( right.scale.x, 1.0f, 1e-5f );
	EXPECT_NEAR( right.scale.y, 1.0f, 1e-5f );
	EXPECT_NEAR( right.scale.z, 1.0f, 1e-5f );
}

TEST( TransformTests, InverseMatrixCancelsOriginalMatrix )
{
	const float     sinHalf = 0.5f;
	const float     cosHalf = 0.8660254f;
	const Transform t( Vec3( 3.0f, 4.0f, -2.0f ), Quat( 0.0f, sinHalf, 0.0f, cosHalf ), Vec3( 2.0f, 2.0f, 2.0f ) );
	const Transform inv = Inverse( t );

	const Matrix44 left  = GetMatrix44FromTransform( t ) * GetMatrix44FromTransform( inv );
	const Matrix44 right = GetMatrix44FromTransform( inv ) * GetMatrix44FromTransform( t );

	EXPECT_NEAR( left.GetRow( 0 ).x, 1.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 1 ).y, 1.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 2 ).z, 1.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 3 ).w, 1.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 0 ).y, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 0 ).z, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 0 ).w, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 1 ).x, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 1 ).z, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 1 ).w, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 2 ).x, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 2 ).y, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 2 ).w, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 3 ).x, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 3 ).y, 0.0f, 1e-4f );
	EXPECT_NEAR( left.GetRow( 3 ).z, 0.0f, 1e-4f );

	EXPECT_NEAR( right.GetRow( 0 ).x, 1.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 1 ).y, 1.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 2 ).z, 1.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 3 ).w, 1.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 0 ).y, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 0 ).z, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 0 ).w, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 1 ).x, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 1 ).z, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 1 ).w, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 2 ).x, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 2 ).y, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 2 ).w, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 3 ).x, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 3 ).y, 0.0f, 1e-4f );
	EXPECT_NEAR( right.GetRow( 3 ).z, 0.0f, 1e-4f );
}

TEST( TransformTests, InverseCancelsRotationAndTranslationForUniformScale )
{
	const Transform t( Vec3( 3.0f, 4.0f, -2.0f ), Normalize( Quat( 0.1f, 0.2f, 0.3f, 0.9f ) ), Vec3( 2.0f, 2.0f, 2.0f ) );

	const Transform identity = t * Inverse( t );

	EXPECT_TRUE( IsClose( identity.position, Vec3::V_Zero, 1e-4f ) );
	EXPECT_NEAR( fabsf( identity.rotation.w ), 1.0f, 1e-5f );
	EXPECT_TRUE( IsClose( identity.scale, Vec3::V_One, 1e-5f ) );
}

TEST( TransformTests, ComposingTransformsMatchesMultiplyingTheirMatrices )
{
	const Transform a( Vec3( 1.0f, 2.0f, 3.0f ), Quat( 0.0f, 0.5f, 0.0f, 0.8660254f ), Vec3( 2.0f, 2.0f, 2.0f ) );
	const Transform b( Vec3( -4.0f, 0.5f, 2.0f ), Quat( 0.5f, 0.0f, 0.0f, 0.8660254f ), Vec3( 0.5f, 0.5f, 0.5f ) );

	const Matrix44 composed   = GetMatrix44FromTransform( a * b );
	const Matrix44 multiplied = GetMatrix44FromTransform( a ) * GetMatrix44FromTransform( b );

	for( int row = 0; row < 4; ++row )
	{
		EXPECT_TRUE( IsClose( composed.GetRow( row ), multiplied.GetRow( row ), 1e-4f ) );
	}
}

TEST( TransformTests, OnlyNoMoveTurnOrScaleIsTheIdentity )
{
	EXPECT_TRUE( Transform().IsIdentity() );
	EXPECT_FALSE( Transform( Vec3( 0.0f, 1e-6f, 0.0f ), Quat(), Vec3::V_One ).IsIdentity() );
	EXPECT_FALSE( Transform( Vec3::V_Zero, Quat( 0.0f, 0.0f, 0.0f, -1.0f ), Vec3::V_One ).IsIdentity() );
	EXPECT_TRUE( Quat() == Quat::V_Identity );
}

TEST( TransformTests, AMatrixSplitsIntoPositionRotationAndScale )
{
	const Quat     rotation = QuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) );
	const Matrix44 matrix   = MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) * MakeRotation( rotation ) * MakeScale( Vec3( 2.0f, 3.0f, 4.0f ) );

	const Transform split = GetTransformFromMatrix44( matrix );
	EXPECT_TRUE( IsClose( split.position, Vec3( 1.0f, 2.0f, 3.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( split.scale, Vec3( 2.0f, 3.0f, 4.0f ), 1e-5f ) );
	EXPECT_NEAR( fabsf( Dot( split.rotation, rotation ) ), 1.0f, 1e-5f );
	EXPECT_TRUE( IsClose( GetMatrix44FromTransform( split ), matrix, 1e-5f ) );
}

TEST( TransformTests, AMirroringMatrixFlipsTheXScale )
{
	// Note: Mirrored along any axis, the X scale takes the flip and the rotation makes up the rest
	const Quat rotation = QuatFromEuler( Vec3( 0.0f, 40.0f, 0.0f ) );
	for( const Vec3& scale : { Vec3( -2.0f, 3.0f, 4.0f ), Vec3( 2.0f, -3.0f, 4.0f ), Vec3( 2.0f, 3.0f, -4.0f ) } )
	{
		const Matrix44  matrix = MakeRotation( rotation ) * MakeScale( scale );
		const Transform split  = GetTransformFromMatrix44( matrix );
		EXPECT_LT( split.scale.x, 0.0f );
		EXPECT_GT( split.scale.y, 0.0f );
		EXPECT_GT( split.scale.z, 0.0f );
		EXPECT_TRUE( IsClose( GetMatrix44FromTransform( split ), matrix, 1e-5f ) );
	}
}
