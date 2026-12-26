#pragma once

#include <core/animation/clipDictionary.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/modelSource.h>
#include <core/model/skeleton.h>

#include <string>
#include <vector>

// The engine's humanoid
constexpr const char* kHumanoidModel        = GAIA3_ASSETS_PATH "characters/humanoid/humanoid.fbx";
constexpr const char* kHumanoidCollider     = GAIA3_ASSETS_PATH "characters/humanoid/humanoid.collider";
constexpr const char* kHumanoidSkeleton     = GAIA3_ASSETS_PATH "characters/humanoid/humanoid.skel";
constexpr const char* kHumanoidClips        = GAIA3_ASSETS_PATH "characters/humanoid/humanoid.clips";
constexpr const char* kHumanoidStateMachine = GAIA3_ASSETS_PATH "characters/humanoid/humanoid.statemachine";

// Note: Also the ones that aren't joints, like the mesh
inline SkeletonHierarchy GetAllBones( const SkeletonData& skeleton )
{
	SkeletonHierarchy hierarchy;
	for( const BoneData& bone : skeleton.bones )
	{
		hierarchy.bones.push_back( { bone.name, bone.parent } );
	}
	return hierarchy;
}

// Note: The model with its clips, which here have the bones of the model instead of those of the .skel
inline bool ImportHumanoid( ModelSource& outHumanoid )
{
	ClipDictionaryData clips;
	if( !FbxFile::Import( kHumanoidModel, outHumanoid ) || !ClipDictionary::ReadFile( kHumanoidClips, clips ) )
		return false;

	clips.UseBonesOf( GetAllBones( outHumanoid.skeleton ) );
	outHumanoid.animationLib = clips.library;
	return true;
}

// Note: A vertex has the index of the bone in the skin, which isn't the one in the skeleton
inline u32 GetFirstBone( const ModelSource::Mesh& mesh, u64 position )
{
	return mesh.skin.bones[mesh.geometry.weights[position][0].bone].bone;
}

// Note: The points of the mesh that move with the foot of that side, ".L" or ".R", or with its toes. They are always the same ones, in the
// same order
inline std::vector<Vec3> GetFootPoints( const ModelSource& humanoid, const SkeletonPose& pose, const char* side )
{
	Skeleton skeleton;
	skeleton.SetData( humanoid.skeleton );
	skeleton.SetPose( pose );

	const PolygonMesh& mesh = humanoid.meshes[0].geometry;
	std::vector<Vec3>  points;
	for( const char* name : { "Foot", "Toes" } )
	{
		const u32      bone = humanoid.FindBone( std::string( name ) + side );
		const Matrix44 move = skeleton.GetObjectMatrix( bone ) * Inverse( humanoid.GetBoneMatrix( bone ) );
		for( u64 i = 0; i < mesh.positions.size(); ++i )
		{
			if( GetFirstBone( humanoid.meshes[0], i ) == bone )
			{
				points.push_back( TransformPoint( move, mesh.positions[i] ) );
			}
		}
	}
	return points;
}

inline u64 GetLowest( const std::vector<Vec3>& points )
{
	u64 lowest = 0;
	for( u64 i = 1; i < points.size(); ++i )
	{
		lowest = points[i].y < points[lowest].y ? i : lowest;
	}
	return lowest;
}

// Note: A jump shows as a bone that changes its speed a lot in one frame. This keeps the largest change, in m/s, of the poses it is given
class TestRoughness
{
public:
	explicit TestRoughness( const SkeletonData& data ) { m_Skeleton.SetData( data ); }

	void AddPose( const SkeletonPose& pose, float frameTime )
	{
		m_Skeleton.SetPose( pose );
		std::vector<Vec3> places;
		std::vector<Vec3> velocities;
		for( u32 bone = 0; bone < m_Skeleton.GetBoneCount(); ++bone )
		{
			places.push_back( TransformPoint( m_Skeleton.GetObjectMatrix( bone ), Vec3::V_Zero ) );
			if( !m_Places.empty() )
			{
				velocities.push_back( ( places[bone] - m_Places[bone] ) / Scalar( frameTime ) );
			}
			if( !m_Velocities.empty() )
			{
				m_Largest = Max( m_Largest, velocities[bone].Distance( m_Velocities[bone] ) );
			}
		}
		m_Places     = places;
		m_Velocities = velocities;
	}

	float GetLargest() const { return m_Largest; }

private:
	Skeleton          m_Skeleton;
	std::vector<Vec3> m_Places;
	std::vector<Vec3> m_Velocities;
	float             m_Largest = 0.0f;
};
