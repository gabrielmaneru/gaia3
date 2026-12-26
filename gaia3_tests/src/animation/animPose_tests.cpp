#include "testHelpers.h"
#include "testHumanoid.h"

#include <core/animation/animPose.h>
#include <core/math/conversions.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/modelSource.h>

namespace
{
const ScaledTransform kDefault( Vec3( 7.0f, 7.0f, 7.0f ), GetQuatFromEuler( Vec3( 50.0f, 0.0f, 0.0f ) ), Vec3( 8.0f, 8.0f, 8.0f ) );
const ScaledTransform kValue( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) ), Vec3( 4.0f, 5.0f, 6.0f ) );
const ScaledTransform kOther( Vec3( 9.0f, 0.0f, 9.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 70.0f ) ), Vec3( 2.0f, 2.0f, 2.0f ) );

AnimPose MakePose( u64 boneCount )
{
	DofData data;
	data.defaults.assign( boneCount, kDefault );
	return AnimPose( data );
}
} // namespace

TEST( AnimPoseTests, WhatNobodyWroteHasItsDefault )
{
	AnimPose pose = MakePose( 3 );
	pose.Write( GetDofId( 1, DofKind::Rotation ), kValue );
	pose.Write( GetDofId( 2, DofKind::Scale ), kValue );
	for( const DofKind kind : kDofKinds )
	{
		EXPECT_FALSE( pose.Has( GetDofId( 0, kind ) ) );
		EXPECT_EQ( pose.Has( GetDofId( 1, kind ) ), kind == DofKind::Rotation );
		EXPECT_EQ( pose.Has( GetDofId( 2, kind ) ), kind == DofKind::Scale );
	}

	const SkeletonPose whole = pose.GetSkeletonPose();
	ASSERT_EQ( whole.bones.size(), 3u );
	EXPECT_EQ( whole.bones[0].position, kDefault.position );
	EXPECT_EQ( whole.bones[1].position, kDefault.position );
	EXPECT_EQ( whole.bones[1].rotation, kValue.rotation );
	EXPECT_EQ( whole.bones[1].scale, kDefault.scale );
	EXPECT_EQ( whole.bones[2].rotation, kDefault.rotation );
	EXPECT_EQ( whole.bones[2].scale, kValue.scale );
}

TEST( AnimPoseTests, AnEmptyPoseOverAnotherHasItsValues )
{
	AnimPose base = MakePose( 1 );
	base.Write( GetDofId( 0, DofKind::Position ), kValue );

	AnimPose over = base.GetEmptyOver();
	ASSERT_EQ( over.GetBoneCount(), 1u );
	for( const DofKind kind : kDofKinds )
	{
		EXPECT_FALSE( over.Has( GetDofId( 0, kind ) ) );
	}
	EXPECT_EQ( over.GetValues( 0 ).position, kValue.position );
	EXPECT_EQ( over.GetValues( 0 ).scale, kDefault.scale );

	// Note: Writing in it doesn't change the one under it
	over.Write( GetDofId( 0, DofKind::Position ), kOther );
	EXPECT_EQ( base.GetValues( 0 ).position, kValue.position );
}

TEST( AnimPoseTests, WritingOverKeepsWhatTheOtherDoesNotHave )
{
	AnimPose base = MakePose( 2 );
	base.Write( GetDofId( 0, DofKind::Position ), kValue );
	base.Write( GetDofId( 0, DofKind::Rotation ), kValue );
	AnimPose layer = base.GetEmptyOver();
	layer.Write( GetDofId( 0, DofKind::Rotation ), kOther );
	layer.Write( GetDofId( 1, DofKind::Scale ), kOther );

	base.WriteOver( layer );
	EXPECT_EQ( base.GetValues( 0 ).position, kValue.position );
	EXPECT_EQ( base.GetValues( 0 ).rotation, kOther.rotation );
	EXPECT_EQ( base.GetValues( 1 ).scale, kOther.scale );
	EXPECT_FALSE( base.Has( GetDofId( 0, DofKind::Scale ) ) );
	EXPECT_FALSE( base.Has( GetDofId( 1, DofKind::Position ) ) );
}

TEST( AnimPoseTests, TheBonesOfTheClipsAreFoundInTheModel )
{
	DofData dofData;
	dofData.defaults.resize( 3 );
	EXPECT_EQ( AnimPose( dofData ).GetClipBone( 1 ), 1u );

	dofData.clipBones = { 2, SkeletonData::kNoParent };
	const AnimPose pose( dofData );
	EXPECT_EQ( pose.GetClipBone( 0 ), 2u );
	EXPECT_EQ( pose.GetEmptyOver().GetClipBone( 0 ), 2u );
	EXPECT_GE( pose.GetClipBone( 1 ), pose.GetBoneCount() );
	EXPECT_GE( pose.GetClipBone( 2 ), pose.GetBoneCount() );
}

TEST( DofDataTests, AModelHasTheRestPoseOfItsBones )
{
	ModelDefinition definition;
	ModelDrawData   drawData;
	ASSERT_TRUE( FbxFile::Import( kHumanoidModel, definition, drawData ) );

	ASSERT_EQ( definition.dofData.defaults.size(), definition.skeletonData.GetBoneCount() );
	for( size_t i = 0; i < definition.dofData.defaults.size(); ++i )
	{
		const ScaledTransform& expected = definition.skeletonData.bones[i].defaultTransform;
		EXPECT_EQ( definition.dofData.defaults[i].position, expected.position ) << i;
		EXPECT_EQ( definition.dofData.defaults[i].rotation, expected.rotation ) << i;
		EXPECT_EQ( definition.dofData.defaults[i].scale, expected.scale ) << i;
	}

	// Note: A model that nothing moves has none
	ModelSource still;
	still.Build( definition, drawData );
	EXPECT_TRUE( definition.dofData.defaults.empty() );
}
