#pragma once

#include <core/model/animationClip.h>
#include <core/model/skeletonData.h>

// Note: Starts with the rest pose, or only gives that without a clip. Each layer replaces the ones before it for the bones it moves
void SampleClip( const AnimationClip* clip, double seconds, const SkeletonData& skeletonData, SkeletonPose& outPose );
