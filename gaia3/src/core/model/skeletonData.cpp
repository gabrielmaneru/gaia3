#include "skeletonData.h"

SkeletonPose SkeletonData::GetRestPose() const
{
	SkeletonPose pose;
	for( const BoneData& bone : bones )
	{
		pose.bones.push_back( bone.defaultTransform );
	}
	return pose;
}
