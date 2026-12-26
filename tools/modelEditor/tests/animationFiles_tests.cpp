#include "animationFiles.h"
#include "gmodelFile.h"
#include "modelOperations.h"
#include "polygonPrimitives.h"
#include "testHelpers.h"

#include <core/animation/clipDictionary.h>
#include <core/model/formats/fbxFile.h>
#include <core/system/resourceManager.h>

#include <gtest/gtest.h>

namespace
{
constexpr u32 kNoBone = ModelSource::kNoIndex;

// Note: A clip that turns that bone
AnimationClip MakeClip( const std::string& name, u32 bone, float degrees = 30.0f )
{
	AnimationClip::Channel channel;
	channel.bone   = bone;
	channel.target = AnimationClip::Target::Rotation;
	channel.curves[0].emplace();
	channel.curves[0]->keys = { { 0, 0.0f, 4 }, { AnimationClip::kTicksPerSecond, degrees, 4 } };

	AnimationClip clip;
	clip.name        = name;
	clip.stop        = AnimationClip::kTicksPerSecond;
	clip.groundSpeed = 1.5f;
	clip.marks       = { { "half", AnimationClip::kTicksPerSecond / 2 } };
	clip.layers      = { AnimationClip::Layer{ "BaseLayer", { channel } } };
	return clip;
}

// Note: A hip with a knee and a hand, and a cube that isn't a joint. Each joint is a meter to the side of the one above
EditableModelSource MakeRobot()
{
	ScaledTransform side;
	side.position = Vec3( 1.0f, 0.0f, 0.0f );

	EditableModelSource source;
	const u32           hip = source.AddBone( "Hip", kNoBone, side, true );
	source.AddBone( "Knee", hip, side, true );
	source.AddBone( "Hand", hip, side, true );
	source.AddMesh( "Cube", PolygonPrimitives::MakeCube( 1.0f ), Matrix44() );
	source.SortBones();
	source.animationLib.clips = { MakeClip( "walk", 1 ) };
	return source;
}

std::vector<std::string> GetClipNames( const ModelSource& source )
{
	std::vector<std::string> names;
	for( const AnimationClip& clip : source.animationLib.clips )
	{
		names.push_back( clip.name );
	}
	return names;
}
} // namespace

class AnimationFilesTests : public ::testing::Test
{
protected:
	void SetUp() override
	{
		m_Directory.Write( "engine/skeletons/.keep", "" );
		m_Directory.Write( "game/characters/testRobot/.keep", "" );
		Restart();
	}

	// Note: Like opening the editor again
	void Restart()
	{
		m_Files.reset();
		m_Manager = new_unique<ResourceManager>();
		ASSERT_TRUE( m_Manager->Init( m_Directory.PathTo( "engine" ), m_Directory.PathTo( "game" ) ) );
		m_Files = new_unique<AnimationFiles>( *m_Manager );
	}

	std::string GetPath( const std::string& file ) const { return m_Directory.PathTo( "game/characters/testRobot/" + file ); }
	bool        Exists( const std::string& file ) const { return std::filesystem::exists( GetPath( file ) ); }

	SkeletonHierarchy ReadSkeleton( const std::string& file ) const
	{
		SkeletonHierarchy hierarchy;
		EXPECT_TRUE( SkeletonAsset::ReadFile( GetPath( file ), hierarchy ) );
		return hierarchy;
	}

	// Note: Writes a model with its files, as the editor does
	void SaveModel( EditableModelSource& source, const std::string& name )
	{
		ASSERT_TRUE( m_Files->Save( source, GetPath( name ) ) );
		ASSERT_TRUE( GModelFile::Save( GetPath( name ), source ) );
		m_Manager->Editor_AddFile( GetPath( name ) );
	}

	EditableModelSource OpenModel( const std::string& name )
	{
		EditableModelSource source;
		EXPECT_TRUE( GModelFile::Load( GetPath( name ), source ) );
		m_Files->Open( source, GetPath( name ) );
		return source;
	}

	ScopedTempDir           m_Directory;
	unique<ResourceManager> m_Manager;
	unique<AnimationFiles>  m_Files;
};

TEST_F( AnimationFilesTests, ANewModelGetsItsFilesNextToIt )
{
	EditableModelSource robot = MakeRobot();
	m_Files->Open( robot, GetPath( "testRobot.fbx" ) );
	EXPECT_EQ( robot.skeletonName, "" );
	EXPECT_TRUE( m_Files->IsSkeletonChanged( robot, GetPath( "testRobot.fbx" ) ) );
	SaveModel( robot, "testRobot.gmodel" );
	EXPECT_EQ( robot.skeletonName, "testRobot" );
	EXPECT_EQ( robot.clipsName, "testRobot" );
	EXPECT_FALSE( m_Files->IsSkeletonChanged( robot, GetPath( "testRobot.gmodel" ) ) );
	EXPECT_FALSE( m_Files->AreClipsChanged( robot, GetPath( "testRobot.gmodel" ) ) );

	// Note: The cube isn't a joint, so other models with the skeleton don't need one
	const SkeletonHierarchy hierarchy = ReadSkeleton( "testRobot.skel" );
	ASSERT_EQ( hierarchy.bones.size(), 3u );
	EXPECT_EQ( hierarchy.FindBone( "Cube" ), kNoBone );

	// Note: The .gmodel doesn't have the clips. The editor gets them from their file
	ModelSource inside;
	ASSERT_TRUE( FbxFile::Import( GetPath( "testRobot.gmodel" ), inside ) );
	EXPECT_TRUE( inside.animationLib.IsEmpty() );
	EXPECT_EQ( inside.skeletonName, "testRobot" );

	Restart();
	LogCapture                log;
	const EditableModelSource opened = OpenModel( "testRobot.gmodel" );
	EXPECT_EQ( log.GetOutput(), "" );
	EXPECT_EQ( opened.clipsName, "testRobot" );
	ASSERT_EQ( opened.animationLib.clips.size(), 1u );
	EXPECT_EQ( opened.animationLib.clips[0].marks, robot.animationLib.clips[0].marks );
	EXPECT_EQ( opened.animationLib.clips[0].groundSpeed, 1.5f );
	EXPECT_EQ( opened.animationLib.clips[0].layers[0].channels[0].bone, opened.FindBone( "Knee" ) );
}

TEST_F( AnimationFilesTests, OnlyWhatChangedIsWritten )
{
	EditableModelSource robot = MakeRobot();
	SaveModel( robot, "testRobot.gmodel" );
	Restart();
	robot = OpenModel( "testRobot.gmodel" );

	// Note: Without the files, a save that writes one is easy to see
	const std::string path = GetPath( "testRobot.gmodel" );
	const auto        save = [&]( bool bSkeleton, bool bClips ) {
		std::filesystem::rename( GetPath( "testRobot.skel" ), GetPath( "skel.old" ) );
		std::filesystem::rename( GetPath( "testRobot.clips" ), GetPath( "clips.old" ) );
		EXPECT_TRUE( m_Files->Save( robot, path ) );
		EXPECT_EQ( Exists( "testRobot.skel" ), bSkeleton );
		EXPECT_EQ( Exists( "testRobot.clips" ), bClips );
		std::filesystem::rename( GetPath( bSkeleton ? "testRobot.skel" : "skel.old" ), GetPath( "testRobot.skel" ) );
		std::filesystem::rename( GetPath( bClips ? "testRobot.clips" : "clips.old" ), GetPath( "testRobot.clips" ) );
	};
	save( false, false );

	const EditableModelSource before        = robot;
	robot.animationLib.clips[0].groundSpeed = 2.0f;
	EXPECT_TRUE( m_Files->AreClipsChanged( robot, path ) );
	save( false, true );
	save( false, false );

	// Note: Undoing after a save is one more change
	robot = before;
	save( false, true );

	// Note: The place of a bone is only in the model. A bone without keys is only in the skeleton
	robot.skeleton.bones[2].defaultTransform.position = Vec3( 5.0f, 0.0f, 0.0f );
	save( false, false );
	ASSERT_TRUE( robot.RenameBone( robot.FindBone( "Hand" ), "Palm" ) );
	EXPECT_TRUE( m_Files->IsSkeletonChanged( robot, path ) );
	save( true, false );
	EXPECT_NE( ReadSkeleton( "testRobot.skel" ).FindBone( "Palm" ), kNoBone );
	ASSERT_TRUE( robot.RenameBone( robot.FindBone( "Knee" ), "Shin" ) );
	save( true, true );
}

TEST_F( AnimationFilesTests, ClipsOfAnotherProgramAreAddedToTheDictionary )
{
	EditableModelSource robot = MakeRobot();
	SaveModel( robot, "testRobot.gmodel" );

	// Note: An .fbx that doesn't name its files, with a clip that is the same, one that isn't, and names that aren't valid
	EditableModelSource imported = MakeRobot();
	imported.animationLib.clips.push_back( MakeClip( "run", 1 ) );
	imported.animationLib.clips.push_back( MakeClip( "run", 2 ) );
	imported.animationLib.clips.push_back( MakeClip( "", 1 ) );
	{
		LogCapture log;
		m_Files->Open( imported, GetPath( "testRobot.fbx" ) );
		EXPECT_TRUE( log.Contains( "were added to testRobot.clips, and saving keeps them: run run.001 Clip" ) ) << log.GetOutput();
		EXPECT_FALSE( log.Contains( "warning" ) ) << log.GetOutput();
	}
	EXPECT_EQ( imported.skeletonName, "testRobot" );
	EXPECT_EQ( imported.clipsName, "testRobot" );
	EXPECT_EQ( GetClipNames( imported ), ( std::vector<std::string>{ "walk", "run", "run.001", "Clip" } ) );
	EXPECT_TRUE( m_Files->AreClipsChanged( imported, GetPath( "testRobot.fbx" ) ) );

	LogCapture          log;
	EditableModelSource different = MakeRobot();
	different.animationLib.clips  = { MakeClip( "walk", 1, 45.0f ) };
	m_Files->Open( different, GetPath( "testRobot.fbx" ) );
	EXPECT_TRUE( log.Contains( "warning: Model Editor: these clips of the model aren't the same as in testRobot.clips, which is the one that is used: walk" ) ) << log.GetOutput();
	EXPECT_EQ( different.animationLib.clips[0].layers[0].channels[0].curves[0]->keys[1].value, 30.0f );
}

TEST_F( AnimationFilesTests, AnOldGModelGivesItsClipsToANewDictionary )
{
	// Note: Before, the clips were in the FBX document of the .gmodel. An .fbx with that node is the same
	EditableModelSource robot = MakeRobot();
	FbxDocument         document;
	ASSERT_TRUE( GModelFile::Save( GetPath( "testRobot.gmodel" ), robot ) );
	ASSERT_TRUE( FbxDocument::Read( GetPath( "testRobot.gmodel" ), document ) );
	FbxDocument old = FbxFile::ToDocument( robot );
	old.nodes.push_back( document.nodes.back() );
	ASSERT_TRUE( old.Write( GetPath( "testRobot.gmodel" ) ) );

	robot = OpenModel( "testRobot.gmodel" );
	EXPECT_EQ( GetClipNames( robot ), std::vector<std::string>{ "walk" } );
	EXPECT_EQ( robot.clipsName, "" );
	SaveModel( robot, "testRobot.gmodel" );
	ClipDictionaryData data;
	ASSERT_TRUE( ClipDictionary::ReadFile( GetPath( "testRobot.clips" ), data ) );
	EXPECT_EQ( data.library.clips.size(), 1u );
	EXPECT_EQ( data.bones, std::vector<std::string>{ "Knee" } );
}

TEST_F( AnimationFilesTests, AnOldModelGetsTheBonesOfItsSkeleton )
{
	EditableModelSource old = MakeRobot();
	SaveModel( old, "testRobot.gmodel" );

	// Note: Another model with the skeleton gives it a foot that its clips move, and puts the hand under the knee
	EditableModelSource robot = old;
	robot.AddBone( "Foot", robot.FindBone( "Knee" ), ScaledTransform(), true );
	ASSERT_TRUE( ModelOperations::SetBoneParent( robot, robot.FindBone( "Hand" ), robot.FindBone( "Knee" ) ) );
	robot.SortBones();
	robot.animationLib.clips.push_back( MakeClip( "kick", robot.FindBone( "Foot" ) ) );
	{
		LogCapture log;
		ASSERT_TRUE( m_Files->Save( robot, GetPath( "testRobot2.gmodel" ) ) );
		EXPECT_TRUE( log.Contains( "it is also the skeleton of others" ) ) << log.GetOutput();
		EXPECT_TRUE( log.Contains( "\n  testRobot.gmodel" ) ) << log.GetOutput();
	}

	Restart();
	const Matrix44 hand = old.GetBoneMatrix( old.FindBone( "Hand" ) );
	{
		LogCapture log;
		old = OpenModel( "testRobot.gmodel" );
		EXPECT_TRUE( log.Contains( "warning: Model Editor: the bones of the model aren't those of testRobot.skel, " ) ) << log.GetOutput();
		EXPECT_TRUE( log.Contains( "They were changed to match it" ) ) << log.GetOutput();
	}
	EXPECT_EQ( old.GetHierarchy().bones, robot.GetHierarchy().bones );
	EXPECT_TRUE( IsClose( old.GetBoneMatrix( old.FindBone( "Hand" ) ), hand, 1e-5f ) );
	EXPECT_TRUE( IsClose( old.GetBoneMatrix( old.FindBone( "Foot" ) ), old.GetBoneMatrix( old.FindBone( "Knee" ) ), 1e-5f ) );
	ASSERT_EQ( old.animationLib.clips.size(), 2u );
	EXPECT_EQ( old.animationLib.clips[1].layers[0].channels[0].bone, old.FindBone( "Foot" ) );

	// Note: So the files don't lose anything
	EXPECT_FALSE( m_Files->IsSkeletonChanged( old, GetPath( "testRobot.gmodel" ) ) );
	EXPECT_FALSE( m_Files->AreClipsChanged( old, GetPath( "testRobot.gmodel" ) ) );
}

TEST_F( AnimationFilesTests, AModelCanHaveBonesOfItsOwn )
{
	EditableModelSource robot = MakeRobot();
	SaveModel( robot, "testRobot.gmodel" );

	EditableModelSource imported = MakeRobot();
	imported.AddBone( "Tail", imported.FindBone( "Hip" ), ScaledTransform(), true );
	imported.SortBones();
	const std::string path = GetPath( "testRobot.fbx" );
	{
		LogCapture log;
		m_Files->Open( imported, path );
		EXPECT_EQ( log.GetOutput(), "" );
	}
	const u32 tail = imported.FindBone( "Tail" );
	EXPECT_TRUE( imported.bones[tail].Editor_bExtra );
	EXPECT_FALSE( imported.IsInSkeleton( tail ) );
	EXPECT_TRUE( imported.IsInSkeleton( imported.FindBone( "Hip" ) ) );
	EXPECT_FALSE( m_Files->IsSkeletonChanged( imported, path ) );
	ASSERT_TRUE( m_Files->Save( imported, path ) );
	EXPECT_EQ( ReadSkeleton( "testRobot.skel" ).FindBone( "Tail" ), kNoBone );

	// Note: And it can go to the skeleton, and out of it
	imported.bones[tail].Editor_bExtra = false;
	EXPECT_TRUE( m_Files->IsSkeletonChanged( imported, path ) );
	ASSERT_TRUE( m_Files->Save( imported, path ) );
	EXPECT_NE( ReadSkeleton( "testRobot.skel" ).FindBone( "Tail" ), kNoBone );
	imported.bones[tail].Editor_bExtra = true;
	EXPECT_TRUE( m_Files->IsSkeletonChanged( imported, path ) );
}

TEST_F( AnimationFilesTests, OnlySomeEditsKeepTheSkeleton )
{
	const EditableModelSource robot = MakeRobot();

	// Note: A new bone, even between two others, is only of the model
	EditableModelSource edited = robot;
	const u32           twist  = edited.AddBone( "Twist", edited.FindBone( "Hip" ), ScaledTransform(), true );
	ASSERT_TRUE( ModelOperations::SetBoneParent( edited, edited.FindBone( "Knee" ), twist ) );
	EXPECT_EQ( AnimationFiles::KeepSkeleton( robot, edited ), "" );
	EXPECT_TRUE( edited.bones[twist].Editor_bExtra );
	edited.SortBones();
	EXPECT_EQ( edited.GetHierarchy().FindDifference( robot.GetHierarchy() ), "" );

	// Note: It can be renamed and deleted, and so can a mesh
	EditableModelSource again = edited;
	ASSERT_TRUE( again.RenameBone( again.FindBone( "Twist" ), "Cape" ) );
	EXPECT_EQ( AnimationFiles::KeepSkeleton( edited, again ), "" );
	EXPECT_FALSE( again.IsInSkeleton( again.FindBone( "Cape" ) ) );
	edited = again;
	ASSERT_TRUE( edited.DeleteBone( edited.FindBone( "Cape" ) ) );
	ASSERT_TRUE( edited.DeleteBone( edited.FindBone( "Cube" ) ) );
	EXPECT_EQ( AnimationFiles::KeepSkeleton( again, edited ), "" );

	edited = robot;
	ASSERT_TRUE( edited.RenameBone( edited.FindBone( "Hand" ), "Palm" ) );
	EXPECT_EQ( AnimationFiles::KeepSkeleton( robot, edited ), "it has no bone Hand" );
	edited = robot;
	ASSERT_TRUE( edited.DeleteBone( edited.FindBone( "Knee" ) ) );
	EXPECT_EQ( AnimationFiles::KeepSkeleton( robot, edited ), "it has no bone Knee" );
	edited = robot;
	ASSERT_TRUE( ModelOperations::SetBoneParent( edited, edited.FindBone( "Hand" ), edited.FindBone( "Knee" ) ) );
	EXPECT_EQ( AnimationFiles::KeepSkeleton( robot, edited ), "its bone Hand is under Knee instead of Hip" );
}

TEST_F( AnimationFilesTests, AModelWithoutJointsKeepsItsSkeletonWithANewOne )
{
	// Note: All its bones are in the skeleton, until it has joints
	EditableModelSource crane;
	const u32           base = crane.AddBone( "Base", kNoBone, ScaledTransform() );
	crane.AddBone( "Arm", base, ScaledTransform() );
	EditableModelSource edited = crane;
	edited.AddBone( "Hook", 1, ScaledTransform(), true );
	EXPECT_EQ( AnimationFiles::KeepSkeleton( crane, edited ), "" );
	EXPECT_EQ( edited.GetHierarchy().bones, crane.GetHierarchy().bones );
}

TEST_F( AnimationFilesTests, AnotherModelWithTheSameNameKeepsItsFiles )
{
	EditableModelSource robot = MakeRobot();
	SaveModel( robot, "testRobot.gmodel" );
	Restart();

	// Note: Nothing says that they are the same skeleton, as it doesn't have its first bone
	EditableModelSource beast;
	beast.AddBone( "Spine", kNoBone, ScaledTransform(), true );
	beast.AddMesh( "Cube", PolygonPrimitives::MakeCube( 1.0f ), Matrix44() );
	beast.animationLib.clips = { MakeClip( "walk", 0 ) };
	m_Files->Open( beast, GetPath( "testRobot.fbx" ) );
	EXPECT_EQ( beast.skeletonName, "" );
	ASSERT_TRUE( m_Files->Save( beast, GetPath( "testRobot.fbx" ) ) );
	EXPECT_EQ( beast.skeletonName, "testRobot2" );
	EXPECT_EQ( beast.clipsName, "testRobot2" );
	EXPECT_EQ( ReadSkeleton( "testRobot.skel" ).bones.size(), 3u );
	EXPECT_EQ( ReadSkeleton( "testRobot2.skel" ).bones.size(), 1u );
}

TEST_F( AnimationFilesTests, AModelThatNothingMovesHasNoFiles )
{
	EditableModelSource cube;
	cube.AddMesh( "Cube", PolygonPrimitives::MakeCube( 1.0f ), Matrix44() );
	m_Files->Open( cube, GetPath( "testCube.fbx" ) );
	ASSERT_TRUE( m_Files->Save( cube, GetPath( "testCube.fbx" ) ) );
	EXPECT_EQ( cube.skeletonName, "" );
	EXPECT_FALSE( Exists( "testCube.skel" ) );
	EXPECT_FALSE( Exists( "testCube.clips" ) );
}

TEST_F( AnimationFilesTests, AnotherFolderGetsItsOwnCopy )
{
	EditableModelSource robot = MakeRobot();
	SaveModel( robot, "testRobot.gmodel" );
	robot.animationLib.clips[0].groundSpeed = 2.0f;

	// Note: The folder of the game can't use the files of others, but all of them can use the engine's
	const std::string engine = m_Directory.PathTo( "engine/characters/testRobot/testRobot.fbx" );
	ASSERT_TRUE( m_Files->Save( robot, engine ) );
	EXPECT_TRUE( std::filesystem::exists( m_Directory.PathTo( "engine/characters/testRobot/testRobot.clips" ) ) );

	// Note: Its first file still doesn't have the change
	EXPECT_TRUE( m_Files->AreClipsChanged( robot, GetPath( "testRobot.gmodel" ) ) );
}

TEST_F( AnimationFilesTests, TheModelCanUseOtherFiles )
{
	EditableModelSource robot = MakeRobot();
	const std::string   path  = GetPath( "testRobot.gmodel" );
	SaveModel( robot, "testRobot.gmodel" );

	// Note: Another dictionary for the same skeleton
	EditableModelSource fighter = robot;
	fighter.clipsName           = "testFights";
	fighter.animationLib.clips  = { MakeClip( "punch", 2 ) };
	ASSERT_TRUE( m_Files->Save( fighter, path ) );
	EXPECT_EQ( m_Files->GetClipsNames( "testRobot", path ), ( std::vector<std::string>{ "testFights", "testRobot" } ) );
	ASSERT_TRUE( m_Files->UseClips( robot, "testFights", path ) );
	EXPECT_EQ( GetClipNames( robot ), std::vector<std::string>{ "punch" } );
	EXPECT_FALSE( m_Files->AreClipsChanged( robot, path ) );

	// Note: Another skeleton, with a bone more. The dictionaries were for the first one, so they stay as they are
	m_Directory.Write( "game/characters/testRobot/testBeast.skel", R"({ "version": 1, "bones": [ { "name": "Hip" }, { "name": "Tail", "parent": "Hip" } ] })" );
	m_Manager->Editor_AddFile( GetPath( "testBeast.skel" ) );
	ASSERT_TRUE( m_Files->UseSkeleton( robot, "testBeast", path ) );
	robot.SortBones();
	EXPECT_EQ( robot.clipsName, "" );
	EXPECT_NE( robot.FindBone( "Tail" ), kNoBone );
	EXPECT_FALSE( m_Files->UseClips( robot, "testFights", path ) );
	EXPECT_TRUE( m_Files->GetClipsNames( "testBeast", path ).empty() );
}
