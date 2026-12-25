#pragma once

#include <core/animation/animationPose.h>

// Note: Goes from the pose from at weight 0 to the pose to at 1, dof by dof in the space of its parent, so limbs keep their length. Both have to
// go over the same pose. A dof that only one of them has comes from the value of that pose, or goes toward it, and one that neither has isn't
// written. outPose can be from or to
void BlendPoses( const AnimationPose& from, const AnimationPose& to, float weight, AnimationPose& outPose );
