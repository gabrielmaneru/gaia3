#include <gtest/gtest.h>

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/rigidTransform.h>
#include <math/scaledTransform.h>
#include <math/vectorTransforms.h>

namespace
{
const RigidTransform kA( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 20.0f, 60.0f, -35.0f ) ) );
const RigidTransform kB( Vec3( -4.0f, 0.5f, 2.0f ), GetQuatFromEuler( Vec3( -70.0f, 10.0f, 5.0f ) ) );
const Vec3           kPoint( 0.3f, -7.0f, 2.0f );
} // namespace

TEST( RigidTransformTests, ComposingMovesAPointLikeEachInTurn )
{
	const RigidTransform composed = kA * kB;
	EXPECT_TRUE( IsClose( TransformPoint( composed, kPoint ), TransformPoint( kA, TransformPoint( kB, kPoint ) ), 1e-5f ) );
	EXPECT_TRUE( kA * RigidTransform::V_Identity == RigidTransform( kA.position, Normalize( kA.rotation ) ) );
}

TEST( RigidTransformTests, TheInverseUndoesIt )
{
	EXPECT_TRUE( IsClose( TransformPoint( Inverse( kA ), TransformPoint( kA, kPoint ) ), kPoint, 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformDirection( Inverse( kA ), TransformDirection( kA, kPoint ) ), kPoint, 1e-5f ) );
}

TEST( RigidTransformTests, MatchesAScaledTransformWithoutScale )
{
	const ScaledTransform scaled( kA );
	EXPECT_TRUE( scaled.scale == Vec3::V_One );
	EXPECT_TRUE( RigidTransform( scaled ) == kA );
	EXPECT_TRUE( IsClose( TransformPoint( kA, kPoint ), TransformPoint( scaled, kPoint ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Inverse( kA ).position, Inverse( scaled ).position, 1e-5f ) );

	const ScaledTransform composed = scaled * ScaledTransform( kB );
	EXPECT_TRUE( IsClose( ( kA * kB ).position, composed.position, 1e-5f ) );
	EXPECT_NEAR( ( kA * kB ).rotation.Dot( composed.rotation ), 1.0f, 1e-5f );
}

TEST( RigidTransformTests, LerpGoesFromOneToTheOther )
{
	const RigidTransform half = Lerp( kA, kB, 0.5f );
	EXPECT_TRUE( IsClose( half.position, ( kA.position + kB.position ) * Scalar( 0.5f ), 1e-5f ) );
	EXPECT_NEAR( half.rotation.Dot( kA.rotation ), half.rotation.Dot( kB.rotation ), 1e-5f );
	EXPECT_TRUE( IsClose( Lerp( kA, kB, 1.0f ).position, kB.position, 1e-5f ) );
}
