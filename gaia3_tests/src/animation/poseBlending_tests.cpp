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

AnimationPose MakeEmptyPose()
{
	DofData data;
	data.defaults.assign( 2, ScaledTransform( Vec3( 10.0f, 0.0f, 0.0f ), MakeTurn( 90.0f ), Vec3( 5.0f, 5.0f, 5.0f ) ) );
	return AnimationPose( data );
}

// Note: Has every dof of the first bone, and none of the second
AnimationPose MakePose( const Vec3& position, const Quat& rotation, const Vec3& scale )
{
	AnimationPose pose = MakeEmptyPose();
	for( const DofKind kind : kDofKinds )
	{
		pose.Write( GetDofId( 0, kind ), ScaledTransform( position, rotation, scale ) );
	}
	return pose;
}

void ExpectSamePose( const AnimationPose& a, const AnimationPose& b )
{
	ASSERT_EQ( a.GetBoneCount(), b.GetBoneCount() );
	for( u32 i = 0; i < a.GetBoneCount(); ++i )
	{
		for( const DofKind kind : kDofKinds )
		{
			EXPECT_EQ( a.Has( GetDofId( i, kind ) ), b.Has( GetDofId( i, kind ) ) ) << i;
		}
		EXPECT_EQ( a.GetValues( i ).position, b.GetValues( i ).position ) << i;
		EXPECT_EQ( a.GetValues( i ).rotation, b.GetValues( i ).rotation ) << i;
		EXPECT_EQ( a.GetValues( i ).scale, b.GetValues( i ).scale ) << i;
	}
}
} // namespace

TEST( PoseBlendingTests, TheEndsAreExactlyEachPose )
{
	// Note: The second rotation is negated, which is the same turn but blending would change its sign
	const AnimationPose from = MakePose( Vec3( 0.1f, 0.2f, 0.3f ), MakeTurn( 13.0f ), Vec3::V_One );
	const AnimationPose to   = MakePose( Vec3( 7.7f, 0.7f, 0.9f ), -MakeTurn( 77.0f ), Vec3( 1.1f, 2.2f, 3.3f ) );

	AnimationPose pose;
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
	const AnimationPose from = MakePose( Vec3( 0.0f, 2.0f, 0.0f ), MakeTurn( 10.0f ), Vec3::V_One );
	const AnimationPose to   = MakePose( Vec3( 4.0f, 0.0f, 0.0f ), MakeTurn( 70.0f ), Vec3( 3.0f, 1.0f, 2.0f ) );

	AnimationPose pose;
	BlendPoses( from, to, 0.5f, pose );
	EXPECT_TRUE( IsClose( pose.GetValues( 0 ).position, Vec3( 2.0f, 1.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( pose.GetValues( 0 ).scale, Vec3( 2.0f, 1.0f, 1.5f ), 1e-6f ) );
	EXPECT_NEAR( fabsf( Dot( pose.GetValues( 0 ).rotation, MakeTurn( 40.0f ) ) ), 1.0f, 1e-6f );

	// Note: Nobody wrote the other bone
	for( const DofKind kind : kDofKinds )
	{
		EXPECT_FALSE( pose.Has( GetDofId( 1, kind ) ) );
	}
}

TEST( PoseBlendingTests, RotationsGoTheShorterWay )
{
	// Note: From 170 to -170 it goes through 180, and not through 0
	const AnimationPose from = MakePose( Vec3::V_Zero, MakeTurn( 170.0f ), Vec3::V_One );
	for( const Quat& turn : { MakeTurn( -170.0f ), -MakeTurn( -170.0f ) } )
	{
		AnimationPose pose;
		BlendPoses( from, MakePose( Vec3::V_Zero, turn, Vec3::V_One ), 0.5f, pose );
		EXPECT_NEAR( fabsf( Dot( pose.GetValues( 0 ).rotation, MakeTurn( 180.0f ) ) ), 1.0f, 1e-6f );
	}
}

TEST( PoseBlendingTests, TheResultCanReplaceEitherPose )
{
	const AnimationPose from = MakePose( Vec3( 0.0f, 2.0f, 0.0f ), MakeTurn( 10.0f ), Vec3::V_One );
	const AnimationPose to   = MakePose( Vec3( 4.0f, 0.0f, 0.0f ), MakeTurn( 70.0f ), Vec3( 3.0f, 1.0f, 2.0f ) );
	AnimationPose       expected;
	BlendPoses( from, to, 0.3f, expected );

	AnimationPose first = from;
	BlendPoses( first, to, 0.3f, first );
	ExpectSamePose( first, expected );
	AnimationPose second = to;
	BlendPoses( from, second, 0.3f, second );
	ExpectSamePose( second, expected );
}

TEST( PoseBlendingTests, ADofThatOnlyOneHasGoesTowardItsDefault )
{
	const ScaledTransform value( Vec3( 2.0f, 0.0f, 0.0f ), MakeTurn( 10.0f ), Vec3::V_One );
	AnimationPose         some = MakeEmptyPose();
	some.Write( GetDofId( 0, DofKind::Position ), value );
	some.Write( GetDofId( 1, DofKind::Rotation ), value );
	const AnimationPose none = MakeEmptyPose();

	// Note: A quarter of the way out, and a quarter of the way in
	AnimationPose leaving;
	BlendPoses( some, none, 0.25f, leaving );
	EXPECT_TRUE( IsClose( leaving.GetValues( 0 ).position, Vec3( 4.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_NEAR( fabsf( Dot( leaving.GetValues( 1 ).rotation, Normalize( Lerp( MakeTurn( 10.0f ), MakeTurn( 90.0f ), 0.25f ) ) ) ), 1.0f, 1e-6f );
	AnimationPose coming;
	BlendPoses( none, some, 0.25f, coming );
	EXPECT_TRUE( IsClose( coming.GetValues( 0 ).position, Vec3( 8.0f, 0.0f, 0.0f ), 1e-6f ) );
	for( const AnimationPose* pose : { &leaving, &coming } )
	{
		EXPECT_FALSE( pose->Has( GetDofId( 0, DofKind::Rotation ) ) );
		EXPECT_FALSE( pose->Has( GetDofId( 0, DofKind::Scale ) ) );
		EXPECT_FALSE( pose->Has( GetDofId( 1, DofKind::Position ) ) );
	}

	// Note: At the end nobody writes it
	AnimationPose gone;
	BlendPoses( some, none, 1.0f, gone );
	EXPECT_FALSE( gone.Has( GetDofId( 0, DofKind::Position ) ) );
	EXPECT_FALSE( gone.Has( GetDofId( 1, DofKind::Rotation ) ) );
}
