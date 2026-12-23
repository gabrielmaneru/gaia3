#pragma once

#include <core/model/animationClip.h>
#include <core/model/skeletonData.h>

// Note: Every bone at rest, then the clip's bones at seconds, layers replacing rather than blending. All at rest without a clip
void SampleClip( const AnimationClip* clip, double seconds, const SkeletonData& skeletonData, SkeletonPose& outPose );
