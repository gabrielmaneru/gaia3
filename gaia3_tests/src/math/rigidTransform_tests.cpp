#include <gtest/gtest.h>

#include <core/math/boundingBox.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/rigidTransform.h>
#include <core/math/scaledTransform.h>
#include <core/math/shapes/capsule.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/ray.h>
#include <core/math/shapes/sphere.h>
#include <core/math/shapes/triangle.h>
#include <core/math/vectorTransforms.h>

#include <math.h>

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

TEST( RigidTransformTests, UnTransformGivesBackWhatWasTransformed )
{
	const RigidTransform back = UnTransform( kA, kA * kB );
	EXPECT_TRUE( IsClose( back.position, kB.position, 1e-5f ) );
	EXPECT_NEAR( fabsf( back.rotation.Dot( kB.rotation ) ), 1.0f, 1e-5f );

	const RigidTransform seen = UnTransform( kA, kB );
	EXPECT_TRUE( IsClose( TransformPoint( kA, TransformPoint( seen, kPoint ) ), TransformPoint( kB, kPoint ), 1e-5f ) );
}

TEST( RigidTransformTests, UnTransformIsAsExactFarAway )
{
	const Vec3 far( 8192.0f, 0.0f, -8192.0f );
	EXPECT_TRUE( UnTransform( RigidTransform( kA.position + far, kA.rotation ), RigidTransform( kB.position + far, kB.rotation ) ) == UnTransform( kA, kB ) );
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

	const ScaledTransform seen = UnTransform( scaled, ScaledTransform( kB ) );
	EXPECT_TRUE( IsClose( UnTransform( kA, kB ).position, seen.position, 1e-5f ) );
	EXPECT_NEAR( UnTransform( kA, kB ).rotation.Dot( seen.rotation ), 1.0f, 1e-5f );
	EXPECT_TRUE( seen.scale == Vec3::V_One );
}

TEST( RigidTransformTests, LerpGoesFromOneToTheOther )
{
	const RigidTransform half = Lerp( kA, kB, 0.5f );
	EXPECT_TRUE( IsClose( half.position, ( kA.position + kB.position ) * Scalar( 0.5f ), 1e-5f ) );
	EXPECT_NEAR( half.rotation.Dot( kA.rotation ), half.rotation.Dot( kB.rotation ), 1e-5f );
	EXPECT_TRUE( IsClose( Lerp( kA, kB, 1.0f ).position, kB.position, 1e-5f ) );
}

// Note: Each shape has its own function for a RigidTransform, which has to give the same as the matrix
TEST( RigidTransformTests, AShapeMovesTheSameAsWithItsMatrix )
{
	const RigidTransform transform( Vec3( 1.0f, -2.0f, 3.0f ), GetQuatFromEuler( Vec3( 20.0f, 70.0f, -40.0f ) ) );
	const Matrix44       matrix = GetMatrix44FromScaledTransform( ScaledTransform( transform ) );
	const Vec3           a( 0.5f, 1.0f, -1.0f );
	const Vec3           b( -2.0f, 0.3f, 0.7f );

	const Ray ray( a, b );
	EXPECT_TRUE( IsClose( ray.Transformed( transform ).origin, ray.Transformed( matrix ).origin, 1e-5f ) );
	EXPECT_TRUE( IsClose( ray.Transformed( transform ).direction, ray.Transformed( matrix ).direction, 1e-5f ) );

	const Triangle triangle( a, b, Vec3::V_Up );
	EXPECT_TRUE( IsClose( triangle.Transformed( transform ).a, triangle.Transformed( matrix ).a, 1e-5f ) );
	EXPECT_TRUE( IsClose( triangle.Transformed( transform ).b, triangle.Transformed( matrix ).b, 1e-5f ) );
	EXPECT_TRUE( IsClose( triangle.Transformed( transform ).c, triangle.Transformed( matrix ).c, 1e-5f ) );

	const Sphere sphere( a, 0.6f );
	EXPECT_TRUE( IsClose( sphere.Transformed( transform ).center, sphere.Transformed( matrix ).center, 1e-5f ) );
	EXPECT_EQ( sphere.Transformed( transform ).radius, sphere.radius );

	const Capsule capsule( Segment( a, b ), 0.6f );
	EXPECT_TRUE( IsClose( capsule.Transformed( transform ).segment.a, capsule.Transformed( matrix ).segment.a, 1e-5f ) );
	EXPECT_TRUE( IsClose( capsule.Transformed( transform ).segment.b, capsule.Transformed( matrix ).segment.b, 1e-5f ) );
	EXPECT_EQ( capsule.Transformed( transform ).radius, capsule.radius );

	const OrientedBox box( a, GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 0.0f, 30.0f, 10.0f ) ) ), Vec3( 1.0f, 2.0f, 3.0f ) );
	Vec3              corners[OrientedBox::kCornerCount];
	Vec3              expected[OrientedBox::kCornerCount];
	box.Transformed( transform ).GetCorners( corners );
	box.Transformed( matrix ).GetCorners( expected );
	for( u32 i = 0; i < OrientedBox::kCornerCount; ++i )
	{
		EXPECT_TRUE( IsClose( corners[i], expected[i], 1e-5f ) ) << i;
	}

	const BoundingBox bounds{ Vec3( -1.0f, -2.0f, -3.0f ), Vec3( 1.0f, 2.0f, 0.0f ) };
	EXPECT_TRUE( IsClose( bounds.Transformed( transform ).min, bounds.Transformed( matrix ).min, 1e-5f ) );
	EXPECT_TRUE( IsClose( bounds.Transformed( transform ).max, bounds.Transformed( matrix ).max, 1e-5f ) );
	EXPECT_TRUE( BoundingBox().Transformed( transform ).IsEmpty() );
}
