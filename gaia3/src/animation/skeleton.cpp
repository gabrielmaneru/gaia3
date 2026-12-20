#include "skeleton.h"

#include <core/log.h>
#include <math/conversions.h>

SkeletonPose SkeletonData::GetRestPose() const
{
	SkeletonPose pose;
	for( const BoneData& bone : bones )
	{
		pose.bones.push_back( bone.defaultTransform );
	}
	return pose;
}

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

	// Note: The step limit stops a broken parent loop
	m_Objects.assign( boneCount, Matrix44() );
	std::vector<bool> bDone( boneCount, false );
	for( const BoneMatrix& boneMatrix : boneMatrices )
	{
		if( boneMatrix.bone < boneCount )
		{
			m_Objects[boneMatrix.bone] = boneMatrix.matrix;
			bDone[boneMatrix.bone]     = true;
		}
	}
	for( u64 i = 0; i < boneCount; ++i )
	{
		std::vector<u32> chain;
		u32              bone = static_cast<u32>( i );
		while( bone < boneCount && !bDone[bone] && chain.size() <= boneCount )
		{
			chain.push_back( bone );
			bone = m_Data->bones[bone].parent;
		}

		Matrix44 parent = bone < boneCount && bDone[bone] ? m_Objects[bone] : m_Data->rootMatrix;
		for( auto it = chain.rbegin(); it != chain.rend(); ++it )
		{
			if( bDone[*it] )
				continue;

			m_Objects[*it] = parent * GetMatrix44FromScaledTransform( m_Pose.bones[*it] );
			bDone[*it]     = true;
			parent         = m_Objects[*it];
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
