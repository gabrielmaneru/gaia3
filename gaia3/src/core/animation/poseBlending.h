#pragma once

#include <core/model/skeletonData.h>

// Note: Goes from the pose from at weight 0 to the pose to at 1, bone by bone in the space of its parent, so limbs keep their length. Both need
// the same bones. outPose can be one of them
void BlendPoses( const SkeletonPose& from, const SkeletonPose& to, float weight, SkeletonPose& outPose );
