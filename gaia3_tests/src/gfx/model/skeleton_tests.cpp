#include "testHelpers.h"

#include <gfx/model/skeleton.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>

#include <string>
#include <utility>
#include <vector>

namespace
{
Vec3 GetOrigin( const Matrix44& matrix )
{
	return Vec3( matrix * Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );
}

bool IsCloseMatrix( const Matrix44& a, const Matrix44& b, float epsilon )
{
	for( int column = 0; column < 4; ++column )
	{
		if( !IsClose( a.col[column], b.col[column], epsilon ) )
			return false;
	}
	return true;
}

Transform MakeTranslation( const Vec3& position )
{
	return Transform( position, Quat(), Vec3::V_One );
}

SkeletonData MakeSkeleton( std::vector<std::pair<u32, Transform>> bones )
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
	return MakeSkeleton( { { SkeletonData::kNoParent, MakeTranslation( Vec3( 10.0f, 0.0f, 0.0f ) ) }, { 0, MakeTranslation( Vec3( 0.0f, 1.0f, 0.0f ) ) } } );
}
} // namespace

TEST( SkeletonTests, BonesAtTheirDefaultSitInsideTheirParentsUnderTheRoot )
{
	SkeletonData data = MakeTwoBones();
	data.rootMatrix   = Transform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ).ToMatrix44();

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
	skeleton.SetLocalTransform( 0, MakeTranslation( Vec3( 0.0f, 0.0f, 5.0f ) ) );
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
	skeleton.SetLocalRotation( 1, QuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) );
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

	skeleton.SetLocalTransform( 1, Transform( Vec3::V_Zero, Quat( 0.0f, 2.0f, 0.0f, 2.0f ), Vec3::V_One ) );
	EXPECT_NEAR( skeleton.GetLocalRotation( 1 ).LengthSq(), 1.0f, 1e-6f );

	ExpectAsserts expected( 1 );
	skeleton.SetLocalRotation( 0, Quat::V_Zero );
}

TEST( SkeletonTests, ObjectMatricesKeepTheShearOfAScaledParent )
{
	// Note: A child turned inside a parent stretched along X can't be one Transform in the object space
	const SkeletonData data = MakeSkeleton( { { SkeletonData::kNoParent, Transform( Vec3::V_Zero, Quat(), Vec3( 2.0f, 1.0f, 1.0f ) ) }, { 0, Transform( Vec3::V_Zero, QuatFromEuler( Vec3( 0.0f, 0.0f, 45.0f ) ), Vec3::V_One ) } } );

	Skeleton skeleton;
	skeleton.Reset( data );
	EXPECT_TRUE( IsCloseMatrix( skeleton.GetObjectMatrix( 1 ), data.bones[0].defaultTransform.ToMatrix44() * data.bones[1].defaultTransform.ToMatrix44(), 1e-6f ) );
}

TEST( SkeletonTests, ParentsArePosedBeforeChildrenWhateverTheirOrder )
{
	const SkeletonData data = MakeSkeleton( { { 1, MakeTranslation( Vec3( 0.0f, 1.0f, 0.0f ) ) }, { SkeletonData::kNoParent, MakeTranslation( Vec3( 5.0f, 0.0f, 0.0f ) ) } } );

	Skeleton skeleton;
	skeleton.Reset( data );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 5.0f, 1.0f, 0.0f ), 1e-5f ) );
}

TEST( SkeletonTests, AParentLoopStillPoses )
{
	const SkeletonData data = MakeSkeleton( { { 1, Transform() }, { 0, Transform() } } );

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
	SkeletonData data = MakeSkeleton( { { 7, MakeTranslation( Vec3( 0.0f, 2.0f, 0.0f ) ) } } );
	data.rootMatrix   = MakeTranslation( Vec3( 1.0f, 0.0f, 0.0f ) ).ToMatrix44();

	Skeleton skeleton;
	skeleton.Reset( data );
	EXPECT_TRUE( IsClose( GetOrigin( skeleton.GetObjectMatrix( 0 ) ), Vec3( 1.0f, 2.0f, 0.0f ), 1e-6f ) );
}
