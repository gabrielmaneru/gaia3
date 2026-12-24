#include "testHelpers.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/skeleton.h>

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

// Note: A root at 10 along X, and a child 1 above it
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
	skeleton.SetData( data );
	ASSERT_EQ( skeleton.GetBoneCount(), 2u );
	EXPECT_EQ( data.GetBoneCount(), 2u );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 20.0f, 2.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( skeleton.GetPose().bones[1].position, Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );
}

TEST( SkeletonTests, APoseMovesTheBoneAndItsChildren )
{
	const SkeletonData data = MakeTwoBones();

	Skeleton skeleton;
	skeleton.SetData( data );
	SkeletonPose pose   = data.GetRestPose();
	pose.bones[0]       = MakeOffset( Vec3( 0.0f, 0.0f, 5.0f ) );
	pose.bones[1].scale = Vec3( 2.0f, 2.0f, 2.0f );
	skeleton.SetPose( pose );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 0.0f, 0.0f, 5.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 0.0f, 1.0f, 5.0f ), 1e-5f ) );
	EXPECT_EQ( skeleton.GetPose().bones[1].scale, Vec3( 2.0f, 2.0f, 2.0f ) );

	skeleton.SetPose( data.GetRestPose() );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 10.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( SkeletonTests, APoseOfOtherBonesIsTheOneAtRest )
{
	const SkeletonData data = MakeTwoBones();

	Skeleton skeleton;
	skeleton.SetData( data );
	for( const u64 boneCount : { 0, 1, 3 } )
	{
		SkeletonPose pose;
		pose.bones.resize( boneCount, MakeOffset( Vec3( 7.0f, 7.0f, 7.0f ) ) );
		skeleton.SetPose( pose );
		ASSERT_EQ( skeleton.GetBoneCount(), 2u );
		EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 10.0f, 1.0f, 0.0f ), 1e-5f ) );
	}
}

TEST( SkeletonTests, ObjectMatricesKeepTheShearOfAScaledParent )
{
	// Note: A turned child whose parent is stretched along X is skewed in the model, so its object matrix can't be a ScaledTransform
	const SkeletonData data = MakeSkeleton( { { SkeletonData::kNoParent, ScaledTransform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 1.0f, 1.0f ) ) }, { 0, ScaledTransform( Vec3::V_Zero, GetQuatFromEuler( Vec3( 0.0f, 0.0f, 45.0f ) ), Vec3::V_One ) } } );

	Skeleton skeleton;
	skeleton.SetData( data );
	EXPECT_TRUE( IsClose( skeleton.GetObjectMatrix( 1 ), GetMatrix44FromScaledTransform( data.bones[0].defaultTransform ) * GetMatrix44FromScaledTransform( data.bones[1].defaultTransform ), 1e-6f ) );
}

TEST( SkeletonTests, ParentsArePosedBeforeChildrenWhateverTheirOrder )
{
	const SkeletonData data = MakeSkeleton( { { 1, MakeOffset( Vec3( 0.0f, 1.0f, 0.0f ) ) }, { SkeletonData::kNoParent, MakeOffset( Vec3( 5.0f, 0.0f, 0.0f ) ) } } );

	Skeleton skeleton;
	skeleton.SetData( data );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 5.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( SkeletonTests, ABoneMatrixTakesThoseUnderItWithIt )
{
	// Note: Adds a bone under the second one, and also gives a bone that the skeleton doesn't have
	SkeletonData data = MakeTwoBones();
	data.bones.push_back( BoneData{ "Tip", 1, MakeOffset( Vec3( 0.0f, 2.0f, 0.0f ) ) } );
	const Matrix44 place = MakeTranslation( Vec3( 5.0f, 5.0f, 5.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );

	Skeleton skeleton;
	skeleton.SetData( data );
	skeleton.SetPose( data.GetRestPose(), { BoneMatrix{ 1, place }, BoneMatrix{ 7, place } } );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 10.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 5.0f, 5.0f, 5.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 2 ) ), Vec3( 3.0f, 5.0f, 5.0f ), 1e-5f ) );

	skeleton.SetPose( data.GetRestPose() );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 1 ) ), Vec3( 10.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( SkeletonTests, AParentLoopStillPoses )
{
	const SkeletonData data = MakeSkeleton( { { 1, ScaledTransform() }, { 0, ScaledTransform() } } );

	Skeleton skeleton;
	skeleton.SetData( data );
	EXPECT_EQ( skeleton.GetBoneCount(), 2u );
}

TEST( SkeletonTests, OtherBonesStartItAgainAtRest )
{
	const SkeletonData data  = MakeTwoBones();
	const SkeletonData other = MakeSkeleton( { { SkeletonData::kNoParent, MakeOffset( Vec3( 3.0f, 0.0f, 0.0f ) ) } } );

	Skeleton skeleton;
	EXPECT_TRUE( skeleton.IsEmpty() );
	skeleton.SetData( data );
	ASSERT_EQ( skeleton.GetBoneCount(), 2u );
	skeleton.SetData( other );
	EXPECT_EQ( skeleton.GetData(), &other );
	ASSERT_EQ( skeleton.GetBoneCount(), 1u );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 3.0f, 0.0f, 0.0f ), 1e-5f ) );

	skeleton.Clear();
	EXPECT_TRUE( skeleton.IsEmpty() );
	EXPECT_EQ( skeleton.GetData(), nullptr );
}

TEST( SkeletonTests, AParentOutOfRangeSitsUnderTheRoot )
{
	SkeletonData data = MakeSkeleton( { { 7, MakeOffset( Vec3( 0.0f, 2.0f, 0.0f ) ) } } );
	data.rootMatrix   = GetMatrix44FromScaledTransform( MakeOffset( Vec3( 1.0f, 0.0f, 0.0f ) ) );

	Skeleton skeleton;
	skeleton.SetData( data );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 1.0f, 2.0f, 0.0f ), 1e-6f ) );
}
