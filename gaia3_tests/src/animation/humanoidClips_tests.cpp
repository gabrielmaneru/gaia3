#include "testHumanoid.h"
#include "testSkinning.h"

#include <core/animation/clipSampling.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/modelSource.h>
#include <core/model/skeleton.h>
#include <core/physics/colliderAsset.h>

#include <gtest/gtest.h>

#include <float.h>
#include <math.h>

namespace
{
constexpr float kGround = 0.01f;
} // namespace

// The clips of the engine's humanoid
class HumanoidClipsTests : public testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "models/humanoid.fbx", m_Source ) );
	}

	const AnimationClip& GetClip( const char* name ) const
	{
		static const AnimationClip kNone;
		const AnimationClip*       clip = m_Source.animationLib.FindClip( name );
		EXPECT_NE( clip, nullptr ) << name;
		return clip != nullptr ? *clip : kNone;
	}

	// Note: part goes from 0 to 1, and starts again after it
	SkeletonPose GetPose( const AnimationClip& clip, float part ) const
	{
		const SkeletonPose pose = GetClipPose( clip, clip.GetLength() * ( part - floorf( part ) ), m_Source.skeleton );
		return pose;
	}

	// Note: The feet go back under the body, as the clips don't move the humanoid. The left foot lands at 0 and leaves the ground at leaves, and
	// the right one half a clip later
	void ExpectFeetAtSpeed( const AnimationClip& clip, float speed, float leaves ) const
	{
		constexpr int kSamples = 60;

		for( const char* side : { ".L", ".R" } )
		{
			const float start = side[1] == 'L' ? 0.0f : 0.5f;
			for( int i = 0; i < kSamples; ++i )
			{
				const float             part   = leaves * static_cast<float>( i ) / static_cast<float>( kSamples );
				const float             next   = leaves * static_cast<float>( i + 1 ) / static_cast<float>( kSamples );
				const std::vector<Vec3> before = GetFootPoints( m_Source, GetPose( clip, start + part ), side );
				const std::vector<Vec3> after  = GetFootPoints( m_Source, GetPose( clip, start + next ), side );
				const u64               lowest = GetLowest( before );
				const float             time   = ( next - part ) * static_cast<float>( clip.GetLength() );
				EXPECT_NEAR( before[lowest].y, 0.0f, kGround ) << clip.name << side << " at " << part;
				EXPECT_NEAR( ( after[lowest].z - before[lowest].z ) / time, speed, speed * 0.05f ) << clip.name << side << " at " << part;
			}
		}
	}

	void ExpectSamePose( const SkeletonPose& a, const SkeletonPose& b, const char* name ) const
	{
		for( u64 bone = 0; bone < a.bones.size(); ++bone )
		{
			EXPECT_TRUE( IsClose( a.bones[bone].position, b.bones[bone].position, 1e-4f ) ) << name << " bone " << bone;
			EXPECT_GT( fabsf( a.bones[bone].rotation.Dot( b.bones[bone].rotation ) ), 1.0f - 1e-5f ) << name << " bone " << bone;
		}
	}

	// Note: The start and the end are sampled themselves, as GetPose goes from the end back to the start
	SkeletonPose GetStart( const char* name ) const { return GetClipPose( GetClip( name ), 0.0, m_Source.skeleton ); }
	SkeletonPose GetEnd( const char* name ) const { return GetClipPose( GetClip( name ), GetClip( name ).GetLength(), m_Source.skeleton ); }

	ModelSource m_Source;
};

TEST_F( HumanoidClipsTests, AllButTheJumpAndTheLandingAreLoops )
{
	ASSERT_EQ( m_Source.animationLib.clips.size(), 9u );
	for( const char* name : { "tpose", "idle", "walk", "jog", "run", "fall", "wave" } )
	{
		ASSERT_GT( GetClip( name ).GetLength(), 0.0 ) << name;
		ExpectSamePose( GetStart( name ), GetEnd( name ), name );
	}
}

TEST_F( HumanoidClipsTests, TheJumpEndsInTheFallAndTheLandingInTheIdle )
{
	EXPECT_NEAR( GetClip( "jump" ).GetLength(), 0.4, 1e-6 );
	EXPECT_NEAR( GetClip( "land" ).GetLength(), 1.0 / 3.0, 1e-6 );
	ExpectSamePose( GetEnd( "jump" ), GetStart( "fall" ), "jump" );
	ExpectSamePose( GetEnd( "land" ), GetStart( "idle" ), "land" );
}

TEST_F( HumanoidClipsTests, TheJumpLeavesTheGroundAtOnce )
{
	const AnimationClip& jump = GetClip( "jump" );
	for( const char* side : { ".L", ".R" } )
	{
		const std::vector<Vec3> first  = GetFootPoints( m_Source, GetPose( jump, 0.0f ), side );
		const std::vector<Vec3> middle = GetFootPoints( m_Source, GetPose( jump, 0.5f ), side );
		EXPECT_NEAR( first[GetLowest( first )].y, 0.0f, kGround ) << side;
		EXPECT_GT( middle[GetLowest( middle )].y, 0.05f ) << side;
	}
}

TEST_F( HumanoidClipsTests, TheLandingBendsTheKneesWithoutMovingTheFeet )
{
	constexpr int kSamples = 60;

	const AnimationClip& land   = GetClip( "land" );
	const u32            pelvis = m_Source.FindBone( "Pelvis" );
	const SkeletonPose   end    = GetEnd( "land" );
	float                lowest = FLT_MAX;
	for( int i = 0; i < kSamples; ++i )
	{
		const SkeletonPose pose = GetPose( land, static_cast<float>( i ) / static_cast<float>( kSamples ) );
		lowest                  = Min( lowest, static_cast<float>( pose.bones[pelvis].position.y ) );
		for( const char* side : { ".L", ".R" } )
		{
			// Note: The toes, as the heel comes down after them
			const std::vector<Vec3> points = GetFootPoints( m_Source, pose, side );
			const std::vector<Vec3> last   = GetFootPoints( m_Source, end, side );
			const u64               toe    = GetLowest( points );
			EXPECT_NEAR( points[toe].y, 0.0f, kGround ) << side << " at " << i;
			EXPECT_TRUE( IsClose( points[toe], last[toe], kGround ) ) << side << " at " << i;
		}
	}
	EXPECT_LT( lowest, end.bones[pelvis].position.y - 0.15f );
}

// Note: Or the ragdoll would jump when it starts from a clip
TEST_F( HumanoidClipsTests, TheJointsStayInTheRangesOfTheRagdoll )
{
	constexpr int kSamples = 120;

	ColliderData ragdoll;
	ASSERT_TRUE( ColliderAsset::ReadFile( GAIA3_ASSETS_PATH "colliders/humanoid.collider", ragdoll ) );
	for( const AnimationClip& clip : m_Source.animationLib.clips )
	{
		for( int i = 0; i < kSamples; ++i )
		{
			const SkeletonPose pose = GetPose( clip, static_cast<float>( i ) / static_cast<float>( kSamples ) );
			for( const ColliderJoint& joint : ragdoll.joints )
			{
				// Note: The bones don't turn at rest, so this is the turn from the first body to the second, seen from the middle of the joint's range
				const ColliderBody& body  = ragdoll.bodies[joint.second];
				const Quat          turn  = ( joint.place.rotation * joint.middle ).Inverse() * pose.bones[body.bone].rotation * joint.place.rotation;
				const bool          bBall = joint.type == JointType::Ball;
				float               angle = 2.0f * atan2f( bBall ? turn.y : turn.x, turn.w );
				angle -= angle > kPi ? 2.0f * kPi : 0.0f;
				angle += angle < -kPi ? 2.0f * kPi : 0.0f;
				EXPECT_GE( angle, joint.lowest - 1e-3f ) << clip.name << " " << body.Editor_label << " at " << i;
				EXPECT_LE( angle, joint.highest + 1e-3f ) << clip.name << " " << body.Editor_label << " at " << i;
				if( bBall )
				{
					const float lean = acosf( Clamp( static_cast<float>( turn.Rotate( Vec3::V_Up ).y ), -1.0f, 1.0f ) );
					EXPECT_LE( lean, joint.cone ) << clip.name << " " << body.Editor_label << " at " << i;
				}
			}
		}
	}
}

TEST_F( HumanoidClipsTests, TheFeetDontGoIntoTheGround )
{
	constexpr int kSamples = 120;

	for( const AnimationClip& clip : m_Source.animationLib.clips )
	{
		for( int i = 0; i < kSamples; ++i )
		{
			const SkeletonPose pose   = GetPose( clip, static_cast<float>( i ) / static_cast<float>( kSamples ) );
			float              lowest = FLT_MAX;
			for( const char* side : { ".L", ".R" } )
			{
				const std::vector<Vec3> points = GetFootPoints( m_Source, pose, side );
				lowest                         = Min( lowest, static_cast<float>( points[GetLowest( points )].y ) );
			}
			EXPECT_GT( lowest, -kGround ) << clip.name << " at " << i;

			// Note: Only these have both feet in the air
			if( clip.name != "run" && clip.name != "jump" && clip.name != "fall" )
			{
				EXPECT_LT( lowest, kGround ) << clip.name << " at " << i;
			}
		}
	}
}

TEST_F( HumanoidClipsTests, APlantedFootGoesAtTheSpeedOfTheClip )
{
	ExpectFeetAtSpeed( GetClip( "walk" ), 1.4f, 0.6f );
	ExpectFeetAtSpeed( GetClip( "jog" ), 2.5f, 0.42f );
	ExpectFeetAtSpeed( GetClip( "run" ), 4.0f, 0.3f );
}

TEST_F( HumanoidClipsTests, TheRightSideDoesTheSameHalfAClipLater )
{
	constexpr int kSamples = 40;

	for( const char* name : { "walk", "jog", "run" } )
	{
		const AnimationClip& clip = GetClip( name );
		for( int i = 0; i < kSamples; ++i )
		{
			const float        part  = static_cast<float>( i ) / static_cast<float>( kSamples );
			const SkeletonPose left  = GetPose( clip, part );
			const SkeletonPose right = GetPose( clip, part + 0.5f );
			for( const char* limb : { "UpperArm", "Forearm", "Thigh", "Shin", "Foot", "Toes" } )
			{
				// Note: Seen in a mirror, the turns around Y and Z go the other way
				const Quat a = left.bones[m_Source.FindBone( std::string( limb ) + ".L" )].rotation;
				const Quat b = right.bones[m_Source.FindBone( std::string( limb ) + ".R" )].rotation;
				EXPECT_GT( fabsf( a.Dot( Quat( b.x, -b.y, -b.z, b.w ) ) ), 1.0f - 1e-4f ) << name << " " << limb << " at " << i;
			}
		}
	}
}
