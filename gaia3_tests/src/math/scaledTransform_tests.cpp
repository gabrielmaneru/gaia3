#include "testAsserts.h"

#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/rigidTransform.h>
#include <core/math/scaledTransform.h>

#include <math.h>

// Note: Known at compile time. Otherwise a global that is made before them would copy zeros
static_assert( Vec2::V_One.y == 1.0f && Vec3::V_Up.y == 1.0f && Vec4::V_One.w == 1.0f );
static_assert( Quat::V_Identity.w == 1.0f );
static_assert( RigidTransform::V_Identity.rotation.w == 1.0f );
static_assert( ScaledTransform::V_Identity.rotation.w == 1.0f && ScaledTransform::V_Identity.scale.x == 1.0f );
static_assert( Matrix33::V_Identity.m22 == 1.0f && Matrix44::V_Identity.m33 == 1.0f );

TEST( ScaledTransformTests, MultiplyWithIdentityPreservesValues )
{
	const ScaledTransform t( Vec3( 1.0f, 2.0f, 3.0f ), Quat( 0.0f, 0.0f, 0.0f, 1.0f ), Vec3( 2.0f, 3.0f, 4.0f ) );
	const ScaledTransform r = t * ScaledTransform::V_Identity;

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

TEST( ScaledTransformTests, MultiplyOperatorDoesNotMutateLeftOperand )
{
	const ScaledTransform lhs( Vec3( 1.0f, 2.0f, 3.0f ), Quat::V_Identity, Vec3( 2.0f, 2.0f, 2.0f ) );
	const ScaledTransform rhs( Vec3( 4.0f, 5.0f, 6.0f ), Quat::V_Identity, Vec3( 3.0f, 3.0f, 3.0f ) );

	const ScaledTransform result = lhs * rhs;

	EXPECT_FLOAT_EQ( lhs.position.x, 1.0f );
	EXPECT_FLOAT_EQ( lhs.position.y, 2.0f );
	EXPECT_FLOAT_EQ( lhs.position.z, 3.0f );
	EXPECT_NE( result.position.x, lhs.position.x );
}

TEST( ScaledTransformTests, MultiplyComposesTranslationRotationAndScale )
{
	ScaledTransform       parent( Vec3( 1.0f, 2.0f, 3.0f ), Quat::V_Identity, Vec3( 2.0f, 3.0f, 4.0f ) );
	const ScaledTransform child( Vec3( 5.0f, 6.0f, 7.0f ), Quat::V_Identity, Vec3( 0.5f, 2.0f, 1.0f ) );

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

TEST( ScaledTransformTests, AZeroScaleIsNotInvertibleAndAssertsWhenInverted )
{
	const ScaledTransform zeroScale( Vec3( 1.0f, 2.0f, 3.0f ), Quat::V_Identity, Vec3( 0.0f, 1.0f, 1.0f ) );
	EXPECT_FALSE( zeroScale.IsInvertible() );
	EXPECT_TRUE( ScaledTransform().IsInvertible() );

	ExpectAsserts expected( 2 );
	Inverse( zeroScale );
	UnTransform( zeroScale, ScaledTransform() );
}

TEST( ScaledTransformTests, InverseComposedWithOriginalProducesIdentityForIdentityRotation )
{
	const ScaledTransform t( Vec3( 11.0f, -3.0f, 5.0f ), Quat::V_Identity, Vec3( 2.0f, 4.0f, 0.5f ) );
	const ScaledTransform inv   = Inverse( t );
	const ScaledTransform left  = t * inv;
	const ScaledTransform right = inv * t;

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

TEST( ScaledTransformTests, InverseMatrixCancelsOriginalMatrix )
{
	const float           sinHalf = 0.5f;
	const float           cosHalf = 0.8660254f;
	const ScaledTransform t( Vec3( 3.0f, 4.0f, -2.0f ), Quat( 0.0f, sinHalf, 0.0f, cosHalf ), Vec3( 2.0f, 2.0f, 2.0f ) );
	const ScaledTransform inv = Inverse( t );

	const Matrix44 left  = GetMatrix44FromScaledTransform( t ) * GetMatrix44FromScaledTransform( inv );
	const Matrix44 right = GetMatrix44FromScaledTransform( inv ) * GetMatrix44FromScaledTransform( t );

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

TEST( ScaledTransformTests, InverseCancelsRotationAndTranslationForUniformScale )
{
	const ScaledTransform t( Vec3( 3.0f, 4.0f, -2.0f ), Normalize( Quat( 0.1f, 0.2f, 0.3f, 0.9f ) ), Vec3( 2.0f, 2.0f, 2.0f ) );

	const ScaledTransform identity = t * Inverse( t );

	EXPECT_TRUE( IsClose( identity.position, Vec3::V_Zero, 1e-4f ) );
	EXPECT_NEAR( fabsf( identity.rotation.w ), 1.0f, 1e-5f );
	EXPECT_TRUE( IsClose( identity.scale, Vec3::V_One, 1e-5f ) );
}

TEST( ScaledTransformTests, UnTransformGivesBackWhatWasTransformed )
{
	// Note: Also works with an uneven or negative scale, where multiplying by the inverse doesn't
	const Quat            rotation = GetQuatFromEuler( Vec3( 20.0f, 60.0f, -35.0f ) );
	const ScaledTransform other( Vec3( -4.0f, 0.5f, 2.0f ), GetQuatFromEuler( Vec3( -70.0f, 10.0f, 5.0f ) ), Vec3( 0.5f, 3.0f, 1.5f ) );
	for( const Vec3& scale : { Vec3( 2.0f, 2.0f, 2.0f ), Vec3( 2.0f, 0.5f, 3.0f ), Vec3( -1.0f, 2.0f, 0.25f ) } )
	{
		const ScaledTransform transform( Vec3( 1.0f, 2.0f, 3.0f ), rotation, scale );
		const ScaledTransform back = UnTransform( transform, transform * other );
		EXPECT_TRUE( IsClose( back.position, other.position, 1e-5f ) );
		EXPECT_NEAR( fabsf( back.rotation.Dot( other.rotation ) ), 1.0f, 1e-5f );
		EXPECT_TRUE( IsClose( back.scale, other.scale, 1e-5f ) );
	}

	const ScaledTransform stretched( Vec3( 1.0f, 2.0f, 3.0f ), rotation, Vec3( 2.0f, 0.5f, 3.0f ) );
	EXPECT_FALSE( IsClose( ( Inverse( stretched ) * ( stretched * other ) ).position, other.position, 0.1f ) );
}

TEST( ScaledTransformTests, UnTransformIsAsExactFarAway )
{
	const Vec3            far( 8192.0f, 0.0f, -8192.0f );
	const ScaledTransform a( Vec3( 0.25f, 1.5f, -0.75f ), GetQuatFromEuler( Vec3( 10.0f, 50.0f, -30.0f ) ), Vec3( 2.0f, 0.5f, 3.0f ) );
	const ScaledTransform b( Vec3( -0.5f, 2.0f, 0.125f ), GetQuatFromEuler( Vec3( -20.0f, 5.0f, 70.0f ) ), Vec3( 1.0f, 3.0f, 2.0f ) );
	const ScaledTransform seen    = UnTransform( a, b );
	const ScaledTransform farSeen = UnTransform( ScaledTransform( a.position + far, a.rotation, a.scale ), ScaledTransform( b.position + far, b.rotation, b.scale ) );
	EXPECT_TRUE( farSeen.position == seen.position );
	EXPECT_TRUE( farSeen.rotation == seen.rotation );
	EXPECT_TRUE( farSeen.scale == seen.scale );
}

TEST( ScaledTransformTests, ComposingTransformsMatchesMultiplyingTheirMatrices )
{
	const ScaledTransform a( Vec3( 1.0f, 2.0f, 3.0f ), Quat( 0.0f, 0.5f, 0.0f, 0.8660254f ), Vec3( 2.0f, 2.0f, 2.0f ) );
	const ScaledTransform b( Vec3( -4.0f, 0.5f, 2.0f ), Quat( 0.5f, 0.0f, 0.0f, 0.8660254f ), Vec3( 0.5f, 0.5f, 0.5f ) );

	const Matrix44 composed   = GetMatrix44FromScaledTransform( a * b );
	const Matrix44 multiplied = GetMatrix44FromScaledTransform( a ) * GetMatrix44FromScaledTransform( b );

	for( int row = 0; row < 4; ++row )
	{
		EXPECT_TRUE( IsClose( composed.GetRow( row ), multiplied.GetRow( row ), 1e-4f ) );
	}
}

TEST( ScaledTransformTests, OnlyNoMoveTurnOrScaleIsTheIdentity )
{
	EXPECT_TRUE( ScaledTransform().IsIdentity() );
	EXPECT_FALSE( ScaledTransform( Vec3( 0.0f, 1e-6f, 0.0f ), Quat(), Vec3::V_One ).IsIdentity() );
	EXPECT_FALSE( ScaledTransform( Vec3::V_Zero, Quat( 0.0f, 0.0f, 0.0f, -1.0f ), Vec3::V_One ).IsIdentity() );
	EXPECT_TRUE( Quat() == Quat::V_Identity );
}
