#include "testHelpers.h"
#include "testHumanoid.h"

#include <core/animation/animationLayer.h>
#include <core/math/mathHelpers.h>
#include <core/math/conversions.h>
#include <core/math/matrixTransforms.h>
#include <core/math/rigidTransform.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/skeleton.h>
#include <core/physics/collider/collider.h>
#include <core/physics/colliderAsset.h>
#include <core/physics/contacts/contacts.h>

namespace
{
constexpr u32 kBody = 0;
constexpr u32 kArm  = 1;
constexpr u32 kHand = 2;
constexpr u32 kLeg  = 3;

// Note: The base leaves every bone at 20 along X. "wave" puts them at 10 and "point" at 0, for four seconds, and "slide" goes from 0 to 4 in the
// same time. "nod" is at 10 too, but only lasts 0.4 seconds
struct Character
{
	Character()
	{
		const ScaledTransform rest( Vec3( 9.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One );
		skeletonData.bones = { { "Body", SkeletonData::kNoParent, rest, 4 }, { "Arm", kBody, rest, 3 }, { "Hand", kArm, rest, 3 }, { "Leg", kBody, rest, 4 } };
		library.clips      = { MakeClip( "wave", 10.0f, 10.0f, 4.0 ), MakeClip( "point", 0.0f, 0.0f, 4.0 ), MakeClip( "slide", 0.0f, 4.0f, 4.0 ), MakeClip( "nod", 10.0f, 10.0f, 0.4 ) };
	}

	static AnimationClip MakeClip( const char* name, float from, float to, double seconds )
	{
		AnimationClip clip;
		clip.name = name;
		clip.stop = static_cast<i64>( seconds * static_cast<double>( AnimationClip::kTicksPerSecond ) );
		clip.layers.push_back( AnimationClip::Layer{ "base", {} } );
		for( u32 bone = 0; bone < 4; ++bone )
		{
			AnimationClip::Channel channel;
			channel.bone   = bone;
			channel.target = AnimationClip::Target::Position;
			channel.curves[0].emplace();
			channel.curves[0]->keys = { AnimationClip::Key{ 0, from, AnimationClip::Key::kLinear }, AnimationClip::Key{ clip.stop, to, AnimationClip::Key::kLinear } };
			clip.layers[0].channels.push_back( channel );
		}
		return clip;
	}

	void Play( const char* clip, const char* bone, bool bLoop, float fadeSeconds ) { layer.Play( clip, bone, bLoop, fadeSeconds, library, skeletonData ); }
	void Advance( float seconds ) { layer.Advance( seconds, library, skeletonData ); }

	float GetPlace( u32 bone ) const
	{
		AnimationPose pose{ DofData( skeletonData ) };
		for( u32 i = 0; i < 4; ++i )
		{
			pose.Write( GetDofId( i, DofKind::Position ), ScaledTransform( Vec3( 20.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) );
		}
		layer.WritePose( library, pose );
		return pose.GetValues( bone ).position.x;
	}

	bool IsOnlyBase() const
	{
		AnimationPose pose{ DofData( skeletonData ) };
		layer.WritePose( library, pose );
		return pose.GetWritten().IsEmpty();
	}

	SkeletonData     skeletonData;
	AnimationLibrary library;
	AnimationLayer   layer;
};
} // namespace

TEST( AnimationLayerTests, ItFadesFromTheBaseAndBackToIt )
{
	Character character;
	EXPECT_FALSE( character.layer.IsPlaying() );
	EXPECT_TRUE( character.IsOnlyBase() );
	character.Advance( 0.1f );
	EXPECT_TRUE( character.IsOnlyBase() );

	character.Play( "wave", "Arm", true, 1.0f );
	EXPECT_TRUE( character.layer.IsPlaying() );
	EXPECT_EQ( character.layer.GetClip(), "wave" );
	EXPECT_EQ( character.layer.GetBone(), "Arm" );
	EXPECT_EQ( character.GetPlace( kArm ), 20.0f );
	character.Advance( 0.25f );
	EXPECT_FLOAT_EQ( character.GetPlace( kArm ), 20.0f - 10.0f * SmoothStep( 0.25f ) );
	EXPECT_FLOAT_EQ( character.GetPlace( kHand ), character.GetPlace( kArm ) );
	EXPECT_FLOAT_EQ( character.layer.GetShare( kHand ), SmoothStep( 0.25f ) );
	EXPECT_EQ( character.layer.GetShare( kLeg ), 0.0f );
	character.Advance( 0.75f );
	EXPECT_EQ( character.layer.GetShare( kHand ), 1.0f );
	EXPECT_EQ( character.GetPlace( kArm ), 10.0f );

	// Note: The bones that aren't under it are exactly the ones of the base
	EXPECT_EQ( character.GetPlace( kBody ), 20.0f );
	EXPECT_EQ( character.GetPlace( kLeg ), 20.0f );

	character.layer.Stop( 1.0f );
	EXPECT_FALSE( character.layer.IsPlaying() );
	character.Advance( 0.5f );
	EXPECT_FLOAT_EQ( character.GetPlace( kArm ), 15.0f );

	// Note: Stopping again doesn't start the fade again
	character.layer.Stop( 1.0f );
	character.Advance( 0.5f );
	EXPECT_TRUE( character.IsOnlyBase() );

	// Note: Without a fade both are at once, also in the middle of one
	character.Play( "wave", "Arm", true, 0.0f );
	EXPECT_EQ( character.GetPlace( kArm ), 10.0f );
	character.layer.Stop( 1.0f );
	character.Advance( 0.1f );
	character.layer.Stop( 0.0f );
	EXPECT_TRUE( character.IsOnlyBase() );
}

TEST( AnimationLayerTests, AnotherClipFadesWithoutGoingBackToTheBase )
{
	Character character;
	character.Play( "wave", "Arm", true, 0.0f );
	character.Play( "point", "Arm", true, 1.0f );
	EXPECT_EQ( character.GetPlace( kArm ), 10.0f );
	character.Advance( 0.5f );
	EXPECT_FLOAT_EQ( character.GetPlace( kArm ), 5.0f );
	character.Advance( 0.5f );
	EXPECT_EQ( character.GetPlace( kArm ), 0.0f );

	// Note: Playing again while it fades out doesn't jump either
	character.layer.Stop( 1.0f );
	character.Advance( 0.5f );
	character.Play( "wave", "Arm", true, 1.0f );
	EXPECT_FLOAT_EQ( character.GetPlace( kArm ), 10.0f );
	character.Advance( 1.0f );
	EXPECT_EQ( character.GetPlace( kArm ), 10.0f );
}

TEST( AnimationLayerTests, AnotherBoneGoesOnFromTheSameMoment )
{
	Character character;
	character.Play( "slide", "Hand", true, 0.0f );
	character.Advance( 2.0f );
	EXPECT_FLOAT_EQ( character.GetPlace( kHand ), 2.0f );
	EXPECT_EQ( character.GetPlace( kArm ), 20.0f );

	// Note: The hand is in both, so it doesn't notice, and the arm comes from the base
	character.Play( "slide", "Arm", true, 1.0f );
	EXPECT_FLOAT_EQ( character.GetPlace( kHand ), 2.0f );
	EXPECT_EQ( character.GetPlace( kArm ), 20.0f );
	character.Advance( 0.5f );
	EXPECT_FLOAT_EQ( character.GetPlace( kHand ), 2.5f );
	EXPECT_FLOAT_EQ( character.GetPlace( kArm ), 11.25f );
	EXPECT_FLOAT_EQ( character.layer.GetShare( kHand ), 1.0f );
	EXPECT_FLOAT_EQ( character.layer.GetShare( kArm ), 0.5f );
	character.Advance( 0.5f );
	EXPECT_FLOAT_EQ( character.GetPlace( kArm ), 3.0f );

	// Note: To a bone that isn't under it, the arm goes back to the base
	character.Play( "slide", "Leg", true, 0.5f );
	character.Advance( 0.5f );
	EXPECT_FLOAT_EQ( character.GetPlace( kLeg ), 3.5f );
	EXPECT_EQ( character.GetPlace( kArm ), 20.0f );

	// Note: With the same bone it starts from the beginning
	character.Play( "slide", "Leg", true, 0.0f );
	EXPECT_EQ( character.GetPlace( kLeg ), 0.0f );
}

TEST( AnimationLayerTests, WithoutALoopItsFadeEndsWithTheClip )
{
	constexpr float kFrame = 1.0f / 64.0f;

	Character character;
	character.Play( "wave", "Arm", false, 0.5f );
	character.Advance( 0.5f );
	EXPECT_EQ( character.GetPlace( kArm ), 10.0f );
	character.Advance( 2.75f );
	EXPECT_TRUE( character.layer.IsPlaying() );
	EXPECT_EQ( character.GetPlace( kArm ), 10.0f );
	character.Advance( 0.25f );
	EXPECT_FALSE( character.layer.IsPlaying() );
	EXPECT_EQ( character.GetPlace( kArm ), 10.0f );
	character.Advance( 0.25f );
	EXPECT_FLOAT_EQ( character.GetPlace( kArm ), 15.0f );
	EXPECT_FALSE( character.IsOnlyBase() );
	character.Advance( 0.25f );
	EXPECT_TRUE( character.IsOnlyBase() );

	// Note: A loop goes on
	character.Play( "wave", "Arm", true, 0.5f );
	character.Advance( 10.0f );
	EXPECT_TRUE( character.layer.IsPlaying() );

	// Note: One shorter than its two fades gives half to each one, so it gets to be whole at 0.2 seconds
	character.layer.Stop( 0.0f );
	character.Play( "nod", "Arm", false, 5.0f );
	float lowest = 20.0f;
	int   frames = 0;
	while( !character.IsOnlyBase() || frames == 0 )
	{
		character.Advance( kFrame );
		lowest = Min( lowest, character.GetPlace( kArm ) );
		++frames;
		ASSERT_LT( frames, 100 );
	}
	EXPECT_NEAR( lowest, 10.0f, 0.1f );
	EXPECT_NEAR( static_cast<float>( frames ) * kFrame, 0.4f, kFrame * 1.5f );

	// Note: Without a fade it stays whole until the end
	character.Play( "nod", "Arm", false, 0.0f );
	character.Advance( 0.375f );
	EXPECT_EQ( character.GetPlace( kArm ), 10.0f );
	character.Advance( 0.0625f );
	EXPECT_TRUE( character.IsOnlyBase() );
}

TEST( AnimationLayerTests, AMissingClipOrBoneLeavesTheBase )
{
	for( const bool bClip : { true, false } )
	{
		LogCapture log;
		Character  character;
		character.Play( bClip ? "dance" : "wave", bClip ? "Arm" : "Tail", true, 1.0f );
		EXPECT_TRUE( log.Contains( bClip ? "warning: Animation layer: clip dance" : "bone Tail is not" ) ) << log.GetOutput();
		EXPECT_FALSE( character.layer.IsPlaying() );
		EXPECT_TRUE( character.IsOnlyBase() );

		// Note: What was playing fades out
		character.Play( "wave", "Arm", true, 0.0f );
		character.Play( bClip ? "dance" : "wave", bClip ? "Arm" : "Tail", true, 1.0f );
		character.Advance( 0.5f );
		EXPECT_FLOAT_EQ( character.GetPlace( kArm ), 15.0f );
	}
}

TEST( AnimationLayerTests, ItFindsItsBoneAfterTheModelIsLoadedAgain )
{
	Character character;
	character.Play( "wave", "Leg", true, 0.0f );
	character.Advance( 0.1f );
	EXPECT_EQ( character.GetPlace( kLeg ), 10.0f );

	// Note: The leg comes before the arm now
	std::vector<BoneData>& bones = character.skeletonData.bones;
	bones                        = { bones[kBody], bones[kLeg], bones[kArm], bones[kHand] };
	bones[1].end                 = 2;
	bones[2].end                 = 4;
	bones[3].end                 = 4;
	bones[3].parent              = 2;
	character.Advance( 0.1f );
	EXPECT_EQ( character.GetPlace( 1 ), 10.0f );
	EXPECT_EQ( character.GetPlace( 2 ), 20.0f );
	EXPECT_EQ( character.GetPlace( 3 ), 20.0f );

	// Note: Without the bone, or the clip, the base is seen alone
	bones[1].name = "Tail";
	character.Advance( 0.1f );
	EXPECT_TRUE( character.IsOnlyBase() );
	bones[1].name = "Leg";
	character.Advance( 0.1f );
	EXPECT_FALSE( character.IsOnlyBase() );
	character.library.clips.clear();
	character.Advance( 0.1f );
	EXPECT_TRUE( character.IsOnlyBase() );
}

TEST( AnimationLayerTests, TheWavingArmDoesNotGoThroughTheBody )
{
	constexpr float kFrame  = 1.0f / 30.0f;
	constexpr int   kStarts = 8;

	ModelSource  source;
	ColliderData data;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "models/humanoid.fbx", source ) );
	ASSERT_TRUE( ColliderAsset::ReadFile( GAIA3_ASSETS_PATH "colliders/humanoid.collider", data ) );
	const u32 arm    = source.FindBone( "UpperArm.R" );
	const u32 armEnd = source.skeleton.bones[arm].end;

	// Note: The shapes of the ragdoll are around the model, so each one goes with its bone
	std::vector<unique<Collider>> colliders;
	std::vector<RigidTransform>   toBone;
	for( const ColliderBody& body : data.bodies )
	{
		RigidTransform pose;
		colliders.push_back( MakeCollider( body.shapes[0], Vec3::V_One, pose ) );
		toBone.push_back( RigidTransform( GetScaledTransformFromMatrix44( Inverse( source.GetBoneMatrix( body.bone ) ) ) ) * pose );
	}

	Skeleton skeleton;
	skeleton.SetData( source.skeleton );
	for( const char* clip : { "idle", "walk", "jog", "run" } )
	{
		for( int start = 0; start < kStarts; ++start )
		{
			// Note: One wave, with its two fades
			Crossfade base;
			base.Play( clip, 0.0f );
			base.Advance( static_cast<float>( start ) / static_cast<float>( kStarts ), source.animationLib );
			AnimationLayer layer;
			layer.Play( "wave", "UpperArm.R", false, 0.25f, source.animationLib, source.skeleton );
			for( float time = 0.0f; time < 2.1f; time += kFrame )
			{
				base.Advance( kFrame, source.animationLib );
				layer.Advance( kFrame, source.animationLib, source.skeleton );
				AnimationPose pose{ DofData( source.skeleton ) };
				base.WritePose( source.animationLib, pose );
				layer.WritePose( source.animationLib, pose );
				skeleton.SetPose( pose.GetSkeletonPose() );

				std::vector<RigidTransform> places;
				for( u64 i = 0; i < data.bodies.size(); ++i )
				{
					places.push_back( RigidTransform( GetScaledTransformFromMatrix44( skeleton.GetObjectMatrix( data.bodies[i].bone ) ) ) * toBone[i] );
				}
				for( u64 i = 0; i < data.bodies.size(); ++i )
				{
					for( u64 j = 0; j < data.bodies.size(); ++j )
					{
						const u32 first  = data.bodies[i].bone;
						const u32 second = data.bodies[j].bone;
						if( first >= arm && first < armEnd && ( second < arm || second >= armEnd ) )
						{
							EXPECT_FALSE( AreTouching( *colliders[i], places[i], *colliders[j], places[j] ) ) << clip << " from " << start << " at " << time << ": " << data.bodies[i].Editor_label << " and " << data.bodies[j].Editor_label;
						}
					}
				}
			}
		}
	}
	EXPECT_EQ( colliders.size(), 15u );
}

// Note: Compared with what running does by itself
TEST( AnimationLayerTests, TheHumanoidWavesAsSmoothlyAsItRuns )
{
	constexpr float kFrame  = 1.0f / 60.0f;
	constexpr float kFade   = 0.25f;
	constexpr int   kStarts = 8;

	ModelSource source;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "models/humanoid.fbx", source ) );
	const u32 arm    = source.FindBone( "UpperArm.R" );
	const u32 armEnd = source.skeleton.bones[arm].end;

	// Note: Waves once from the arm, starting at some moment of the base, and stops before the end
	const auto getRoughestFn = [&]( const char* clip, float start, bool bWaves ) {
		Crossfade base;
		base.Play( clip, 0.0f );
		base.Advance( start, source.animationLib );
		AnimationLayer layer;
		TestRoughness  roughness( source.skeleton );
		for( int frame = 0; frame < 90; ++frame )
		{
			if( bWaves && frame == 5 )
			{
				layer.Play( "wave", "UpperArm.R", true, kFade, source.animationLib, source.skeleton );
			}
			if( frame == 55 )
			{
				layer.Stop( kFade );
			}
			base.Advance( kFrame, source.animationLib );
			layer.Advance( kFrame, source.animationLib, source.skeleton );

			AnimationPose pose{ DofData( source.skeleton ) };
			base.WritePose( source.animationLib, pose );
			const AnimationPose before = pose;
			layer.WritePose( source.animationLib, pose );
			roughness.AddPose( pose.GetSkeletonPose(), kFrame );

			const bool bOnlyBase = !bWaves || frame < 5 || frame > 75;
			for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
			{
				if( bOnlyBase || bone < arm || bone >= armEnd )
				{
					EXPECT_EQ( pose.GetValues( bone ).rotation, before.GetValues( bone ).rotation );
					EXPECT_EQ( pose.GetValues( bone ).position, before.GetValues( bone ).position );
				}
			}
		}
		return roughness.GetLargest();
	};

	const float allowed = getRoughestFn( "run", 0.0f, false ) * 1.25f;
	for( const char* clip : { "idle", "walk", "jog", "run" } )
	{
		for( int i = 0; i < kStarts; ++i )
		{
			const float start = static_cast<float>( i ) / static_cast<float>( kStarts );
			EXPECT_LT( getRoughestFn( clip, start, true ), allowed ) << clip << " from " << start;
		}
	}
}
