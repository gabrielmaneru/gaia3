#include "testHelpers.h"
#include "testHumanoid.h"

#include <core/model/formats/fbxFile.h>
#include <core/model/skeletonAsset.h>
#include <core/system/resourceManager.h>

#include <gtest/gtest.h>

namespace
{
constexpr u32 kNoBone = SkeletonHierarchy::kNoBone;

void ExpectError( const std::string& text, const std::string& error )
{
	SCOPED_TRACE( text );
	LogCapture        log;
	SkeletonHierarchy hierarchy;
	hierarchy.bones = { { "Old", kNoBone } };
	EXPECT_FALSE( SkeletonAsset::ReadText( text, hierarchy ) );
	EXPECT_TRUE( log.Contains( "error: Skeleton: " + error ) ) << log.GetOutput();

	// Note: A file that isn't valid doesn't change what there was
	EXPECT_EQ( hierarchy.bones.size(), 1u );
}

void ExpectBonesError( const std::string& bones, const std::string& error )
{
	ExpectError( R"({ "version": 1, "bones": [ )" + bones + " ] }", error );
}
} // namespace

TEST( SkeletonAssetTests, TheHumanoidComesBackTheSame )
{
	ModelSource humanoid;
	ASSERT_TRUE( FbxFile::Import( kHumanoidModel, humanoid ) );
	SkeletonHierarchy hierarchy;
	for( const BoneData& bone : humanoid.skeleton.bones )
	{
		hierarchy.bones.push_back( { bone.name, bone.parent } );
	}

	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "characters/testRobot.skel" );
	ASSERT_TRUE( SkeletonAsset::Editor_WriteFile( path, hierarchy ) );
	LogCapture        log;
	SkeletonHierarchy loaded;
	ASSERT_TRUE( SkeletonAsset::ReadFile( path, loaded ) );
	EXPECT_EQ( log.GetOutput(), "" );
	EXPECT_EQ( loaded.bones, hierarchy.bones );
	EXPECT_EQ( loaded.FindBone( "Foot.R" ), humanoid.FindBone( "Foot.R" ) );
	EXPECT_EQ( loaded.FindBone( "Tail" ), kNoBone );
}

TEST( SkeletonAssetTests, TheFileIsEasyToRead )
{
	SkeletonHierarchy hierarchy;
	hierarchy.bones = { { "Hip", kNoBone }, { "A \"leg\"", 0 }, { "Prop", kNoBone } };
	EXPECT_EQ( SkeletonAsset::Editor_WriteText( hierarchy ), "{\n"
	                                                         "\t\"version\": 1,\n"
	                                                         "\t\"bones\": [\n"
	                                                         "\t\t{ \"name\": \"Hip\" },\n"
	                                                         "\t\t{ \"name\": \"A \\\"leg\\\"\", \"parent\": \"Hip\" },\n"
	                                                         "\t\t{ \"name\": \"Prop\" }\n"
	                                                         "\t]\n"
	                                                         "}\n" );

	SkeletonHierarchy loaded;
	ASSERT_TRUE( SkeletonAsset::ReadText( SkeletonAsset::Editor_WriteText( hierarchy ), loaded ) );
	EXPECT_EQ( loaded.bones, hierarchy.bones );
}

TEST( SkeletonAssetTests, EachMistakeGivesAnError )
{
	ExpectError( "", "it isn't valid JSON" );
	ExpectError( "[]", "it isn't a .skel" );
	ExpectError( "{}", "it isn't a .skel" );
	ExpectError( R"({ "version": 2, "bones": [ { "name": "Hip" } ] })", "it isn't a .skel of version 1 or older" );
	ExpectError( R"({ "version": 1, "bone": [] })", "the file has \"bone\", which doesn't exist" );
	ExpectError( R"({ "version": 1 })", "it has no bones" );
	ExpectError( R"({ "version": 1, "bones": [] })", "it has no bones" );

	ExpectBonesError( "1", "bone 1 has no name" );
	ExpectBonesError( R"({ "name": "Hip" }, { "name": "" })", "bone 2 has no name" );
	ExpectBonesError( R"({ "name": "Hip", "position": [ 0, 1, 0 ] })", "bone 1 has \"position\", which doesn't exist" );
	ExpectBonesError( R"({ "name": "Hip" }, { "name": "Hip" })", "bone Hip is repeated" );
	ExpectBonesError( R"({ "name": "Hip", "parent": "Hip" })", "bone Hip is under \"Hip\", which isn't a bone before it" );
	ExpectBonesError( R"({ "name": "Knee", "parent": "Hip" }, { "name": "Hip" })", "bone Knee is under \"Hip\", which isn't a bone before it" );
	ExpectBonesError( R"({ "name": "Hip", "parent": 0 })", "bone Hip is under \"\", which isn't a bone before it" );

	// Note: The bones under another one go together
	ExpectBonesError( R"({ "name": "Hip" }, { "name": "Prop" }, { "name": "Knee", "parent": "Hip" })", "bone Knee isn't next to the others under Hip" );
}

TEST( SkeletonAssetTests, OnlyTheNamesAndParentsHaveToBeTheSame )
{
	SkeletonHierarchy skeleton;
	skeleton.bones = { { "Hip", kNoBone }, { "Knee", 0 }, { "Hand", 0 } };

	SkeletonHierarchy other;
	other.bones = { { "Hip", kNoBone }, { "Hand", 0 }, { "Knee", 0 } };
	EXPECT_EQ( skeleton.FindDifference( other ), "" );

	other.bones = { { "Hip", kNoBone }, { "Hand", 0 }, { "Knee", 1 } };
	EXPECT_EQ( skeleton.FindDifference( other ), "its bone Knee is under Hand instead of Hip" );
	other.bones = { { "Hip", kNoBone }, { "Knee", 0 }, { "Hand", kNoBone } };
	EXPECT_EQ( skeleton.FindDifference( other ), "its bone Hand is under none instead of Hip" );
	other.bones = { { "Hip", kNoBone }, { "Knee", 0 } };
	EXPECT_EQ( skeleton.FindDifference( other ), "it has no bone Hand" );
	other.bones = { { "Hip", kNoBone }, { "Knee", 0 }, { "Hand", 0 }, { "Tail", 0 } };
	EXPECT_EQ( skeleton.FindDifference( other ), "" );
	EXPECT_EQ( other.FindDifference( skeleton ), "it has no bone Tail" );

	// Note: A model can also have a bone of its own between two of the skeleton
	other.bones = { { "Hip", kNoBone }, { "Twist", 0 }, { "Knee", 1 }, { "Hand", 0 } };
	EXPECT_EQ( skeleton.FindDifference( other ), "" );
}

TEST( SkeletonAssetTests, TheManagerFindsAndSavesIt )
{
	ScopedTempDir directory;
	directory.Write( "characters/testRobot/testRobot.skel", R"({ "version": 1, "bones": [ { "name": "Hip" } ] })" );
	directory.Write( "skeletons/testBroken.skel", "{}" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );
	const shared<SkeletonAsset> robot = manager.FindResource<SkeletonAsset>( "testRobot", true );
	ASSERT_NE( robot, nullptr );
	EXPECT_EQ( robot->GetHierarchy().bones.size(), 1u );

	SkeletonHierarchy copy;
	ASSERT_TRUE( robot->Editor_SaveAsInternal( directory.PathTo( "copy.skel" ) ) );
	ASSERT_TRUE( SkeletonAsset::ReadFile( directory.PathTo( "copy.skel" ), copy ) );
	EXPECT_EQ( copy.bones, robot->GetHierarchy().bones );
	EXPECT_TRUE( robot->Unload() );
	EXPECT_TRUE( robot->GetHierarchy().bones.empty() );

	LogCapture log;
	EXPECT_EQ( manager.FindResource<SkeletonAsset>( "testBroken", true ), nullptr );
	EXPECT_TRUE( log.Contains( "error: SkeletonAsset testBroken" ) );
}
