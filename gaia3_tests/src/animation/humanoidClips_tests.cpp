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
		SkeletonPose pose;
		SampleClip( &clip, clip.GetLength() * ( part - floorf( part ) ), m_Source.skeleton, pose );
		return pose;
	}

	// Note: The points of the mesh that move with this foot or its toes. They are always the same ones, in the same order
	std::vector<Vec3> GetFootPoints( const SkeletonPose& pose, const char* side ) const
	{
		Skeleton skeleton;
		skeleton.SetData( m_Source.skeleton );
		skeleton.SetPose( pose );

		const PolygonMesh& mesh = m_Source.meshes[0].geometry;
		std::vector<Vec3>  points;
		for( const char* name : { "Foot", "Toes" } )
		{
			const u32      bone = m_Source.FindBone( std::string( name ) + side );
			const Matrix44 move = skeleton.GetObjectMatrix( bone ) * Inverse( m_Source.GetBoneMatrix( bone ) );
			for( u64 i = 0; i < mesh.positions.size(); ++i )
			{
				if( mesh.weights[i][0].bone == bone )
				{
					points.push_back( TransformPoint( move, mesh.positions[i] ) );
				}
			}
		}
		return points;
	}

	static u64 GetLowest( const std::vector<Vec3>& points )
	{
		u64 lowest = 0;
		for( u64 i = 1; i < points.size(); ++i )
		{
			lowest = points[i].y < points[lowest].y ? i : lowest;
		}
		return lowest;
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
				const std::vector<Vec3> before = GetFootPoints( GetPose( clip, start + part ), side );
				const std::vector<Vec3> after  = GetFootPoints( GetPose( clip, start + next ), side );
				const u64               lowest = GetLowest( before );
				const float             time   = ( next - part ) * static_cast<float>( clip.GetLength() );
				EXPECT_NEAR( before[lowest].y, 0.0f, kGround ) << clip.name << side << " at " << part;
				EXPECT_NEAR( ( after[lowest].z - before[lowest].z ) / time, speed, speed * 0.05f ) << clip.name << side << " at " << part;
			}
		}
	}

	ModelSource m_Source;
};

TEST_F( HumanoidClipsTests, AllOfThemAreLoops )
{
	ASSERT_EQ( m_Source.animationLib.clips.size(), 5u );
	for( const char* name : { "tpose", "idle", "walk", "run", "wave" } )
	{
		// Note: The end is sampled itself, without going back to the start
		const AnimationClip& clip = GetClip( name );
		ASSERT_GT( clip.GetLength(), 0.0 ) << name;
		SkeletonPose first;
		SkeletonPose last;
		SampleClip( &clip, 0.0, m_Source.skeleton, first );
		SampleClip( &clip, clip.GetLength(), m_Source.skeleton, last );
		for( u64 bone = 0; bone < first.bones.size(); ++bone )
		{
			EXPECT_TRUE( IsClose( first.bones[bone].position, last.bones[bone].position, 1e-4f ) ) << name << " bone " << bone;
			EXPECT_GT( fabsf( first.bones[bone].rotation.Dot( last.bones[bone].rotation ) ), 1.0f - 1e-5f ) << name << " bone " << bone;
		}
	}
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
				const std::vector<Vec3> points = GetFootPoints( pose, side );
				lowest                         = Min( lowest, static_cast<float>( points[GetLowest( points )].y ) );
			}
			EXPECT_GT( lowest, -kGround ) << clip.name << " at " << i;

			// Note: Only the run has both feet in the air
			if( clip.name != "run" )
			{
				EXPECT_LT( lowest, kGround ) << clip.name << " at " << i;
			}
		}
	}
}

TEST_F( HumanoidClipsTests, APlantedFootGoesAtTheSpeedOfTheClip )
{
	ExpectFeetAtSpeed( GetClip( "walk" ), 1.4f, 0.6f );
	ExpectFeetAtSpeed( GetClip( "run" ), 4.0f, 0.3f );
}

TEST_F( HumanoidClipsTests, TheRightSideDoesTheSameHalfAClipLater )
{
	constexpr int kSamples = 40;

	for( const char* name : { "walk", "run" } )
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
