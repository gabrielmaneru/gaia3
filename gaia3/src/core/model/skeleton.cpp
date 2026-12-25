#include "skeleton.h"

#include <core/math/conversions.h>
#include <core/system/log.h>

void Skeleton::SetData( const SkeletonData& data )
{
	m_Data = &data;
	SetPose( data.GetRestPose() );
}

void Skeleton::SetPose( const SkeletonPose& pose, const std::vector<BoneMatrix>& boneMatrices )
{
	GAIA_ASSERT( m_Data != nullptr );
	const u64 boneCount = m_Data->GetBoneCount();
	m_Pose              = pose.bones.size() == boneCount ? pose : m_Data->GetRestPose();

	m_Objects.assign( boneCount, Matrix44() );
	std::vector<bool> bPlaced( boneCount, false );
	for( const BoneMatrix& boneMatrix : boneMatrices )
	{
		if( boneMatrix.bone < boneCount )
		{
			m_Objects[boneMatrix.bone] = boneMatrix.matrix;
			bPlaced[boneMatrix.bone]   = true;
		}
	}

	// Note: A parent always comes before its children
	for( u32 bone = 0; bone < boneCount; ++bone )
	{
		if( !bPlaced[bone] )
		{
			const u32       parent       = m_Data->bones[bone].parent;
			const Matrix44& parentMatrix = parent < bone ? m_Objects[parent] : m_Data->rootMatrix;
			m_Objects[bone]              = parentMatrix * GetMatrix44FromScaledTransform( m_Pose.bones[bone] );
		}
	}
}

void Skeleton::Clear()
{
	m_Data = nullptr;
	m_Pose.bones.clear();
	m_Objects.clear();
}

const Matrix44& Skeleton::GetObjectMatrix( u32 bone ) const
{
	GAIA_ASSERT( bone < m_Objects.size() );
	return m_Objects[bone];
}
