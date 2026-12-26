#include "testHelpers.h"
#include "testHumanoid.h"

#include <core/animation/clipDictionary.h>
#include <core/model/formats/fbxFile.h>
#include <core/system/resourceManager.h>

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace
{
void ExpectSameLibrary( const AnimationLibrary& actual, const AnimationLibrary& expected )
{
	EXPECT_EQ( actual.frameRate, expected.frameRate );
	ASSERT_EQ( actual.clips.size(), expected.clips.size() );
	for( u64 i = 0; i < expected.clips.size(); ++i )
	{
		const AnimationClip& a = actual.clips[i];
		const AnimationClip& e = expected.clips[i];
		SCOPED_TRACE( "clip " + e.name );
		EXPECT_EQ( a.name, e.name );
		EXPECT_EQ( a.start, e.start );
		EXPECT_EQ( a.stop, e.stop );
		EXPECT_EQ( a.marks, e.marks );
		EXPECT_EQ( a.groundSpeed, e.groundSpeed );
		ASSERT_EQ( a.layers.size(), e.layers.size() );
		for( u64 layer = 0; layer < e.layers.size(); ++layer )
		{
			EXPECT_EQ( a.layers[layer].name, e.layers[layer].name );
			ASSERT_EQ( a.layers[layer].channels.size(), e.layers[layer].channels.size() );
			for( u64 channel = 0; channel < e.layers[layer].channels.size(); ++channel )
			{
				const AnimationClip::Channel& actualChannel   = a.layers[layer].channels[channel];
				const AnimationClip::Channel& expectedChannel = e.layers[layer].channels[channel];
				EXPECT_EQ( actualChannel.bone, expectedChannel.bone );
				EXPECT_EQ( actualChannel.target, expectedChannel.target );
				EXPECT_EQ( actualChannel.rotationOrder, expectedChannel.rotationOrder );
				EXPECT_EQ( actualChannel.defaultValue, expectedChannel.defaultValue );
				for( int axis = 0; axis < 3; ++axis )
				{
					ASSERT_EQ( actualChannel.curves[axis].has_value(), expectedChannel.curves[axis].has_value() );
					if( expectedChannel.curves[axis].has_value() )
					{
						EXPECT_EQ( actualChannel.curves[axis]->defaultValue, expectedChannel.curves[axis]->defaultValue );
						EXPECT_EQ( actualChannel.curves[axis]->keys, expectedChannel.curves[axis]->keys );
					}
				}
			}
		}
	}
}

// Note: A clip that turns the knee, with everything that a clip can have
ClipDictionaryData MakeDictionary()
{
	AnimationClip::Channel channel;
	channel.bone          = 1;
	channel.target        = AnimationClip::Target::Rotation;
	channel.rotationOrder = EulerOrder::ZYX;
	channel.defaultValue  = Vec3( 0.1f, 0.0f, -90.0f );
	channel.curves[1].emplace();
	channel.curves[1]->defaultValue = 1.0f / 3.0f;
	channel.curves[1]->keys         = { { 0, 0.1f, 4 }, { 12345678901, -2.5e-7f, 3080, { 0.0f, 1.0f / 3.0f } } };

	AnimationClip clip;
	clip.name        = "kick";
	clip.stop        = AnimationClip::kTicksPerSecond;
	clip.groundSpeed = 1.4f;
	clip.marks       = { { "hit", 12345678901 } };
	clip.layers      = { AnimationClip::Layer{ "base", { channel } } };

	ClipDictionaryData data;
	data.skeleton          = "testRobot";
	data.bones             = { "Hip", "Knee" };
	data.library.frameRate = 30000.0 / 1001.0;
	data.library.clips     = { clip };
	return data;
}

void ExpectError( const std::string& text, const std::string& error )
{
	SCOPED_TRACE( text );
	LogCapture         log;
	ClipDictionaryData data;
	data.skeleton = "old";
	EXPECT_FALSE( ClipDictionary::ReadText( text, data ) );
	EXPECT_TRUE( log.Contains( "error: Clip dictionary: " + error ) ) << log.GetOutput();

	// Note: A file that isn't valid doesn't change what there was
	EXPECT_EQ( data.skeleton, "old" );
	EXPECT_TRUE( data.library.IsEmpty() );
}

void ExpectClipsError( const std::string& clips, const std::string& error )
{
	ExpectError( R"({ "version": 1, "skeleton": "testRobot", "frameRate": 30, "clips": [ )" + clips + " ] }", error );
}

// Note: Of a clip called a
void ExpectClipError( const std::string& members, const std::string& error )
{
	ExpectClipsError( R"({ "name": "a", "start": 0, "stop": 9, )" + members + " }", "clip a" + error );
}

void ExpectChannelError( const std::string& channel, const std::string& error )
{
	ExpectClipError( R"("layers": [ { "name": "base", "channels": [ )" + channel + " ] } ]", ", layer 1, channel 1" + error );
}

void ExpectCurveError( const std::string& curve, const std::string& error )
{
	ExpectChannelError( R"({ "bone": "Hip", "target": "Scale", "y": )" + curve + " }", ", y," + error );
}
} // namespace

TEST( ClipDictionaryTests, TheClipsOfTheHumanoidComeBackTheSame )
{
	ModelSource humanoid;
	ASSERT_TRUE( ImportHumanoid( humanoid ) );
	ASSERT_EQ( humanoid.animationLib.clips.size(), 9u );
	const SkeletonHierarchy hierarchy = GetAllBones( humanoid.skeleton );

	ClipDictionaryData written;
	written.skeleton = "testRobot";
	written.library  = humanoid.animationLib;
	for( const BoneData& bone : humanoid.skeleton.bones )
	{
		written.bones.push_back( bone.name );
	}

	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "characters/testRobot.clips" );
	ASSERT_TRUE( ClipDictionary::Editor_WriteFile( path, written ) );
	LogCapture         log;
	ClipDictionaryData loaded;
	ASSERT_TRUE( ClipDictionary::ReadFile( path, loaded ) );
	loaded.UseBonesOf( hierarchy );
	EXPECT_EQ( log.GetOutput(), "" );
	EXPECT_EQ( loaded.skeleton, "testRobot" );
	EXPECT_EQ( loaded.bones, written.bones );
	ExpectSameLibrary( loaded.library, humanoid.animationLib );

	// Note: Writing it again gives the same file, so saving without changes doesn't show in git
	EXPECT_TRUE( ClipDictionary::Editor_WriteText( loaded ) == ClipDictionary::Editor_WriteText( written ) );
}

TEST( ClipDictionaryTests, TheFilesOfTheHumanoidFitTogether )
{
	ModelSource humanoid;
	ASSERT_TRUE( FbxFile::Import( kHumanoidModel, humanoid ) );
	EXPECT_EQ( humanoid.skeletonName, "humanoid" );
	EXPECT_TRUE( humanoid.animationLib.IsEmpty() );
	SkeletonHierarchy skeleton;
	ASSERT_TRUE( SkeletonAsset::ReadFile( kHumanoidSkeleton, skeleton ) );
	EXPECT_EQ( skeleton.FindDifference( humanoid.GetHierarchy() ), "" );

	LogCapture         log;
	ClipDictionaryData clips;
	ASSERT_TRUE( ClipDictionary::ReadFile( kHumanoidClips, clips ) );
	EXPECT_EQ( clips.skeleton, "humanoid" );
	clips.UseBonesOf( skeleton );
	EXPECT_EQ( log.GetOutput(), "" );
}

TEST( ClipDictionaryTests, EverythingInAClipComesBackTheSame )
{
	const ClipDictionaryData written = MakeDictionary();
	const std::string        text    = ClipDictionary::Editor_WriteText( written );
	ClipDictionaryData       loaded;
	ASSERT_TRUE( ClipDictionary::ReadText( text, loaded ) );
	EXPECT_EQ( loaded.bones, std::vector<std::string>{ "Knee" } );
	loaded.UseBonesOf( SkeletonHierarchy{ { { "Hip", SkeletonHierarchy::kNoBone }, { "Knee", 0 } } } );
	ExpectSameLibrary( loaded.library, written.library );

	// Note: Each key is in its own line, with the shortest numbers
	EXPECT_NE( text.find( "\t[ 0, 0.1, 4 ],\n" ), std::string::npos ) << text;
	EXPECT_NE( text.find( "\t[ 12345678901, -2.5e-07, 3080, 0, 0.33333334 ]\n" ), std::string::npos ) << text;
}

TEST( ClipDictionaryTests, ItsClipsFollowTheBonesOfTheSkeleton )
{
	constexpr u32 kNoBone = SkeletonHierarchy::kNoBone;
	LogCapture    log;

	// Note: The skeleton got another bone before those of the clip
	ClipDictionaryData data = MakeDictionary();
	data.library.clips[0].layers[0].channels.push_back( data.library.clips[0].layers[0].channels[0] );
	data.library.clips[0].layers[0].channels[1].bone = 0;
	data.UseBonesOf( SkeletonHierarchy{ { { "Root", kNoBone }, { "Hip", 0 }, { "Knee", 1 } } } );
	const std::vector<AnimationClip::Channel>& channels = data.library.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 2u );
	EXPECT_EQ( channels[0].bone, 2u );
	EXPECT_EQ( channels[1].bone, 1u );
	EXPECT_EQ( data.bones, ( std::vector<std::string>{ "Root", "Hip", "Knee" } ) );
	EXPECT_EQ( log.GetOutput(), "" );

	// Note: And then it lost one of them
	data.bones = { "Root", "Hip", "Knee" };
	data.UseBonesOf( SkeletonHierarchy{ { { "Root", kNoBone }, { "Hip", 0 } } } );
	ASSERT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].bone, 1u );
	EXPECT_EQ( log.GetOutput(), "warning: Clip dictionary: it moves the bone Knee, which the skeleton testRobot doesn't have\n" );

	// Note: Losing one that no clip moves is fine
	data.UseBonesOf( SkeletonHierarchy{ { { "Hip", kNoBone } } } );
	EXPECT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].bone, 0u );
}

TEST( ClipDictionaryTests, EachMistakeOfTheFileGivesAnError )
{
	ExpectError( "", "it isn't valid JSON" );
	ExpectError( "{}", "it isn't a .clips" );
	ExpectError( R"({ "version": 2 })", "it isn't a .clips of version 1 or older" );
	ExpectError( R"({ "version": 1, "skeletons": "a" })", "the file has \"skeletons\", which doesn't exist" );
	ExpectError( R"({ "version": 1, "frameRate": 30, "clips": [] })", "it doesn't say its skeleton" );
	ExpectError( R"({ "version": 1, "skeleton": "a", "frameRate": 0, "clips": [] })", "its frameRate isn't a number above 0" );
	ExpectError( R"({ "version": 1, "skeleton": "a", "frameRate": 30, "clips": {} })", "its clips aren't a list" );
}

TEST( ClipDictionaryTests, EachMistakeOfAClipGivesAnError )
{
	ExpectClipsError( "1", "clip 1 isn't valid" );
	ExpectClipsError( R"({ "name": "" })", "clip 1 has no name" );
	ExpectClipsError( R"({ "name": "a", "start": 0, "stop": 1 }, { "name": "a", "start": 0, "stop": 1 })", "clip a is repeated" );
	ExpectClipsError( R"({ "name": "a", "start": 0 })", "clip a needs a start, and a stop that isn't before it" );
	ExpectClipsError( R"({ "name": "a", "start": 2, "stop": 1 })", "clip a needs a start, and a stop that isn't before it" );
	ExpectClipError( R"("speed": 1)", " has \"speed\", which doesn't exist" );
	ExpectClipError( R"("groundSpeed": "fast")", " has a groundSpeed that isn't a number" );
	ExpectClipError( R"("marks": 1)", " has marks that aren't a list" );
	ExpectClipError( R"("marks": [ { "name": "hit" } ])", ", mark 1 has no time" );
	ExpectClipError( R"("marks": [ { "time": 1 } ])", ", mark 1 has no name" );
	ExpectClipError( R"("layers": 1)", " has layers that aren't a list" );
	ExpectClipError( R"("layers": [ { "name": "base" } ])", ", layer 1, needs a name and channels" );
	ExpectClipError( R"("layers": [ { "name": "base", "channels": [], "weight": 1 } ])", ", layer 1, has \"weight\", which doesn't exist" );
}

TEST( ClipDictionaryTests, EachMistakeOfAChannelGivesAnError )
{
	ExpectChannelError( "1", " needs a bone and a target" );
	ExpectChannelError( R"({ "bone": "Hip" })", " needs a bone and a target" );
	ExpectChannelError( R"({ "bone": "Hip", "target": "Color" })", ": its target doesn't exist" );
	ExpectChannelError( R"({ "bone": "Hip", "target": "Rotation", "order": "XXX" })", ": its order doesn't exist" );
	ExpectChannelError( R"({ "bone": "Hip", "target": "Rotation", "default": [ 1, 2 ] })", " has a default that isn't three numbers" );
	ExpectChannelError( R"({ "bone": "Hip", "target": "Rotation", "w": {} })", " has \"w\", which doesn't exist" );

	ExpectCurveError( "1", " has no keys" );
	ExpectCurveError( "{}", " has no keys" );
	ExpectCurveError( R"({ "keys": [], "default": "a" })", " has a default that isn't a number" );
	for( const char* key : { "1", "[ 0, 1 ]", "[ 0.5, 1, 4 ]", "[ 0, \"a\", 4 ]", "[ 0, 1, 4, 1, 1, 1, 1, 1 ]", "[ 0, 1, 4, \"a\" ]" } )
	{
		ExpectCurveError( R"({ "keys": [ [ -1, 1, 4 ], )" + std::string( key ) + " ] }", ": key 2 isn't valid" );
	}
	ExpectCurveError( R"({ "keys": [ [ 5, 1, 4 ], [ 5, 1, 4 ] ] })", ": key 2 isn't after the one before it" );
}

TEST( ClipDictionaryTests, TheManagerFindsItWithItsSkeleton )
{
	ScopedTempDir            directory;
	const ClipDictionaryData data = MakeDictionary();
	directory.Write( "characters/testRobot/testRobot.skel", R"({ "version": 1, "bones": [ { "name": "Root" }, { "name": "Hip", "parent": "Root" }, { "name": "Knee", "parent": "Hip" } ] })" );
	directory.Write( "characters/testRobot/testRobot.clips", ClipDictionary::Editor_WriteText( data ) );
	directory.Write( "clips/testLost.clips", R"({ "version": 1, "skeleton": "testNobody", "frameRate": 30, "clips": [] })" );

	ResourceManager manager;
	ASSERT_TRUE( manager.Init( "", directory.GetPath() ) );
	const shared<ClipDictionary> robot = manager.FindResource<ClipDictionary>( "testRobot", true );
	ASSERT_NE( robot, nullptr );
	ASSERT_NE( robot->GetSkeleton().GetPointer(), nullptr );
	EXPECT_EQ( robot->GetSkeleton().GetPointer()->GetHierarchy().bones.size(), 3u );
	ASSERT_EQ( robot->GetLibrary().clips.size(), 1u );
	EXPECT_EQ( robot->GetLibrary().clips[0].layers[0].channels[0].bone, 2u );

	// Note: Without its skeleton nothing says which bones its clips move
	LogCapture log;
	EXPECT_EQ( manager.FindResource<ClipDictionary>( "testLost", true ), nullptr );
	EXPECT_TRUE( log.Contains( "error: ClipDictionary testLost: its skeleton testNobody is not available" ) ) << log.GetOutput();
}
