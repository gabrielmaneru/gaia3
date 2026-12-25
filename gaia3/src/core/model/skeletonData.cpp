#include "skeletonData.h"

u32 SkeletonData::FindBone( std::string_view name ) const
{
	for( u32 i = 0; i < bones.size(); ++i )
	{
		if( bones[i].name == name )
			return i;
	}
	return kNoParent;
}

SkeletonPose SkeletonData::GetRestPose() const
{
	SkeletonPose pose;
	for( const BoneData& bone : bones )
	{
		pose.bones.push_back( bone.defaultTransform );
	}
	return pose;
}
