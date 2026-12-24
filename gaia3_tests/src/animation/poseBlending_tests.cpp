#include "testHelpers.h"

#include <core/animation/poseBlending.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>

#include <math.h>

namespace
{
Quat MakeTurn( float degrees )
{
	return GetQuatFromEuler( Vec3( 0.0f, degrees, 0.0f ) );
}

SkeletonPose MakePose( const Vec3& position, const Quat& rotation, const Vec3& scale )
{
	SkeletonPose pose;
	pose.bones = { ScaledTransform( position, rotation, scale ), ScaledTransform() };
	return pose;
}

void ExpectSamePose( const SkeletonPose& a, const SkeletonPose& b )
{
	ASSERT_EQ( a.bones.size(), b.bones.size() );
	for( size_t i = 0; i < a.bones.size(); ++i )
	{
		EXPECT_EQ( a.bones[i].position, b.bones[i].position ) << i;
		EXPECT_EQ( a.bones[i].rotation, b.bones[i].rotation ) << i;
		EXPECT_EQ( a.bones[i].scale, b.bones[i].scale ) << i;
	}
}
} // namespace

TEST( PoseBlendingTests, TheEndsAreExactlyEachPose )
{
	// Note: The second rotation is negated, which is the same turn but blending would change its sign
	const SkeletonPose from = MakePose( Vec3( 0.1f, 0.2f, 0.3f ), MakeTurn( 13.0f ), Vec3::V_One );
	const SkeletonPose to   = MakePose( Vec3( 7.7f, 0.7f, 0.9f ), -MakeTurn( 77.0f ), Vec3( 1.1f, 2.2f, 3.3f ) );

	SkeletonPose pose;
	BlendPoses( from, to, 0.0f, pose );
	ExpectSamePose( pose, from );
	BlendPoses( from, to, 1.0f, pose );
	ExpectSamePose( pose, to );

	// Note: Outside the range it stays at the ends
	BlendPoses( from, to, -0.5f, pose );
	ExpectSamePose( pose, from );
	BlendPoses( from, to, 1.5f, pose );
	ExpectSamePose( pose, to );
}

TEST( PoseBlendingTests, HalfWayIsInTheMiddle )
{
	const SkeletonPose from = MakePose( Vec3( 0.0f, 2.0f, 0.0f ), MakeTurn( 10.0f ), Vec3::V_One );
	const SkeletonPose to   = MakePose( Vec3( 4.0f, 0.0f, 0.0f ), MakeTurn( 70.0f ), Vec3( 3.0f, 1.0f, 2.0f ) );

	SkeletonPose pose;
	BlendPoses( from, to, 0.5f, pose );
	ASSERT_EQ( pose.bones.size(), 2u );
	EXPECT_TRUE( IsClose( pose.bones[0].position, Vec3( 2.0f, 1.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( pose.bones[0].scale, Vec3( 2.0f, 1.0f, 1.5f ), 1e-6f ) );
	EXPECT_NEAR( fabsf( Dot( pose.bones[0].rotation, MakeTurn( 40.0f ) ) ), 1.0f, 1e-6f );

	// Note: The bone that is the same in both doesn't move
	EXPECT_TRUE( pose.bones[1].IsIdentity() );
}

TEST( PoseBlendingTests, RotationsGoTheShorterWay )
{
	// Note: From 170 to -170 it goes through 180, and not through 0
	const SkeletonPose from = MakePose( Vec3::V_Zero, MakeTurn( 170.0f ), Vec3::V_One );
	for( const Quat& turn : { MakeTurn( -170.0f ), -MakeTurn( -170.0f ) } )
	{
		SkeletonPose pose;
		BlendPoses( from, MakePose( Vec3::V_Zero, turn, Vec3::V_One ), 0.5f, pose );
		EXPECT_NEAR( fabsf( Dot( pose.bones[0].rotation, MakeTurn( 180.0f ) ) ), 1.0f, 1e-6f );
	}
}

TEST( PoseBlendingTests, TheResultCanReplaceEitherPose )
{
	const SkeletonPose from = MakePose( Vec3( 0.0f, 2.0f, 0.0f ), MakeTurn( 10.0f ), Vec3::V_One );
	const SkeletonPose to   = MakePose( Vec3( 4.0f, 0.0f, 0.0f ), MakeTurn( 70.0f ), Vec3( 3.0f, 1.0f, 2.0f ) );
	SkeletonPose       expected;
	BlendPoses( from, to, 0.3f, expected );

	SkeletonPose first = from;
	BlendPoses( first, to, 0.3f, first );
	ExpectSamePose( first, expected );
	SkeletonPose second = to;
	BlendPoses( from, second, 0.3f, second );
	ExpectSamePose( second, expected );
}
