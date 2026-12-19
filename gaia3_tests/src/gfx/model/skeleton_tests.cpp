#include "testHelpers.h"

#include <gfx/model/matrixPalette.h>
#include <gfx/model/poseBuffer.h>
#include <gfx/model/skeleton.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>

#include <string>
#include <utility>
#include <vector>

namespace
{
Vec3 GetOrigin( const Matrix44& matrix )
{
	return Vec3( matrix * Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );
}

ScaledTransform MakeOffset( const Vec3& position )
{
	return ScaledTransform( position, Quat(), Vec3::V_One );
}

SkeletonData MakeSkeleton( std::vector<std::pair<u32, ScaledTransform>> bones )
{
	SkeletonData data;
	for( u64 i = 0; i < bones.size(); ++i )
	{
		data.bones.push_back( BoneData{ "Bone" + std::to_string( i ), bones[i].first, bones[i].second } );
	}
	return data;
}

// Note: A root at 10 along X, and a child 1 up it
SkeletonData MakeTwoBones()
{
	return MakeSkeleton( { { SkeletonData::kNoParent, MakeOffset( Vec3( 10.0f, 0.0f, 0.0f ) ) }, { 0, MakeOffset( Vec3( 0.0f, 1.0f, 0.0f ) ) } } );
}
} // namespace

TEST( SkeletonTests, BonesAtTheirDefaultSitInsideTheirParentsUnderTheRoot )
{
	SkeletonData data = MakeTwoBones();
	data.rootMatrix   = GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ) );

	Skeleton skeleton;
	skeleton.Reset( data );
	ASSERT_EQ( skeleton.GetBoneCount(), 2u );
	EXPECT_EQ( data.GetBoneCount(), 2u );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 20.0f, 2.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( 1 ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );
}

TEST( SkeletonTests, ASetLocalMovesTheBoneAndItsChildrenOncePosed )
{
	const SkeletonData data = MakeTwoBones();

	Skeleton skeleton;
	skeleton.Reset( data );
	skeleton.SetLocalTransform( 0, MakeOffset( Vec3( 0.0f, 0.0f, 5.0f ) ) );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 10.0f, 1.0f, 0.0f ), 1e-5f ) );

	skeleton.Pose( data );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 0.0f, 0.0f, 5.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 0.0f, 1.0f, 5.0f ), 1e-5f ) );

	skeleton.ResetLocals( data );
	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( 0 ), Vec3( 10.0f, 0.0f, 0.0f ), 1e-6f ) );
}

TEST( SkeletonTests, EachPartOfALocalCanBeSetOnItsOwn )
{
	const SkeletonData data = MakeTwoBones();

	Skeleton skeleton;
	skeleton.Reset( data );
	skeleton.SetLocalPosition( 1, Vec3( 3.0f, 0.0f, 0.0f ) );
	skeleton.SetLocalRotation( 1, GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
	skeleton.SetLocalScale( 1, Vec3( 2.0f, 2.0f, 2.0f ) );

	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( 1 ), Vec3( 3.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( skeleton.GetLocalScale( 1 ), Vec3( 2.0f, 2.0f, 2.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( skeleton.GetLocalRotation( 1 ).Rotate( Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-5f ) );

	skeleton.Pose( data );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 13.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( SkeletonTests, SettingARotationNormalizesIt )
{
	Skeleton skeleton;
	skeleton.Reset( MakeTwoBones() );

	skeleton.SetLocalRotation( 0, Quat( 0.0f, 0.0f, 0.0f, 3.0f ) );
	EXPECT_NEAR( skeleton.GetLocalRotation( 0 ).LengthSq(), 1.0f, 1e-6f );

	skeleton.SetLocalTransform( 1, ScaledTransform( Vec3::V_Zero, Quat( 0.0f, 2.0f, 0.0f, 2.0f ), Vec3::V_One ) );
	EXPECT_NEAR( skeleton.GetLocalRotation( 1 ).LengthSq(), 1.0f, 1e-6f );

	ExpectAsserts expected( 1 );
	skeleton.SetLocalRotation( 0, Quat::V_Zero );
}

TEST( SkeletonTests, ObjectMatricesKeepTheShearOfAScaledParent )
{
	// Note: A child turned inside a parent stretched along X can't be one ScaledTransform in the object space
	const SkeletonData data = MakeSkeleton( { { SkeletonData::kNoParent, ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 1.0f, 1.0f ) ) }, { 0, ScaledTransform( Vec3::V_Zero, GetQuatFromEuler( Vec3( 0.0f, 0.0f, 45.0f ) ), Vec3::V_One ) } } );

	Skeleton skeleton;
	skeleton.Reset( data );
	EXPECT_TRUE( IsClose( skeleton.GetObjectMatrix( 1 ), GetMatrix44FromScaledTransform( data.bones[0].defaultTransform ) * GetMatrix44FromScaledTransform( data.bones[1].defaultTransform ), 1e-6f ) );
}

TEST( SkeletonTests, ParentsArePosedBeforeChildrenWhateverTheirOrder )
{
	const SkeletonData data = MakeSkeleton( { { 1, MakeOffset( Vec3( 0.0f, 1.0f, 0.0f ) ) }, { SkeletonData::kNoParent, MakeOffset( Vec3( 5.0f, 0.0f, 0.0f ) ) } } );

	Skeleton skeleton;
	skeleton.Reset( data );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 5.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( SkeletonTests, APlacedBoneTakesThoseUnderItWithIt )
{
	// Note: One more under the second, and another that isn't in the skeleton
	SkeletonData data = MakeTwoBones();
	data.bones.push_back( BoneData{ "Tip", 1, MakeOffset( Vec3( 0.0f, 2.0f, 0.0f ) ) } );
	const Matrix44 place = MakeTranslation( Vec3( 5.0f, 5.0f, 5.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );

	Skeleton skeleton;
	skeleton.Pose( data, { PlacedBone{ 1, place }, PlacedBone{ 7, place } } );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 10.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 5.0f, 5.0f, 5.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 2 ) ), Vec3( 3.0f, 5.0f, 5.0f ), 1e-5f ) );
	EXPECT_TRUE( skeleton.HasPlacedBones() );

	skeleton.Pose( data );
	EXPECT_FALSE( skeleton.HasPlacedBones() );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 10.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( SkeletonTests, AParentLoopStillPoses )
{
	const SkeletonData data = MakeSkeleton( { { 1, ScaledTransform() }, { 0, ScaledTransform() } } );

	Skeleton skeleton;
	skeleton.Reset( data );
	EXPECT_EQ( skeleton.GetBoneCount(), 2u );
}

TEST( SkeletonTests, PosingNewDataStartsItAtItsDefault )
{
	const SkeletonData data = MakeTwoBones();

	Skeleton skeleton;
	skeleton.Pose( data );
	ASSERT_EQ( skeleton.GetBoneCount(), 2u );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 10.0f, 1.0f, 0.0f ), 1e-5f ) );

	skeleton.Clear();
	EXPECT_TRUE( skeleton.IsEmpty() );
}

TEST( SkeletonTests, AParentOutOfRangeSitsUnderTheRoot )
{
	SkeletonData data = MakeSkeleton( { { 7, MakeOffset( Vec3( 0.0f, 2.0f, 0.0f ) ) } } );
	data.rootMatrix   = GetMatrix44FromScaledTransform( MakeOffset( Vec3( 1.0f, 0.0f, 0.0f ) ) );

	Skeleton skeleton;
	skeleton.Reset( data );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 1.0f, 2.0f, 0.0f ), 1e-6f ) );
}

TEST( SkeletonPoseTests, PosedBoundsHoldEveryBlendOfTheMatrices )
{
	BoundingBox bounds;
	bounds.Add( -Vec3::V_One );
	bounds.Add( Vec3::V_One );

	SkeletonPose pose;
	pose.matrices = std::vector<Matrix44>{ MakeTranslation( Vec3::V_Right * Scalar( 4.0f ) ), GetMatrix44FromEuler( Vec3( 0.0f, 0.0f, 45.0f ), EulerOrder::XYZ ) * MakeScale( Vec3( 2.0f, 1.0f, 1.0f ) ) };

	const BoundingBox posed     = pose.GetPosedBounds( bounds );
	const Vec3        corners[] = { Vec3( -1.0f, -1.0f, -1.0f ), Vec3( 1.0f, -1.0f, 1.0f ), Vec3( -1.0f, 1.0f, 1.0f ), Vec3( 1.0f, 1.0f, -1.0f ), Vec3( 0.3f, -0.7f, 0.2f ) };
	for( const Vec3& corner : corners )
	{
		const Vec3 first  = TransformPoint( pose.matrices[0], corner );
		const Vec3 second = TransformPoint( pose.matrices[1], corner );
		for( float weight = 0.0f; weight <= 1.0f; weight += 0.25f )
		{
			EXPECT_TRUE( posed.Contains( first * Scalar( weight ) + second * Scalar( 1.0f - weight ) ) );
		}
	}
}

TEST( SkeletonPoseTests, AnEmptyPoseHasEmptyBounds )
{
	BoundingBox bounds;
	bounds.Add( Vec3::V_One );

	EXPECT_TRUE( SkeletonPose().GetPosedBounds( bounds ).IsEmpty() );
}

TEST( PoseBufferTests, AnEmptyPoseLeavesItEmptyWithoutTheGpu )
{
	PoseBuffer buffer;
	buffer.Upload( SkeletonPose() );
	EXPECT_TRUE( buffer.IsEmpty() );
	EXPECT_EQ( buffer.GetMatrixCount(), 0u );

	// Note: Nothing to bind or free, so neither needs a GL context
	buffer.Bind();
	buffer.Destroy();

	const PoseBuffer copy = buffer;
	EXPECT_TRUE( copy.IsEmpty() );
}
