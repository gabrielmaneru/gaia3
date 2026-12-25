#pragma once

#include <core/animation/animationPose.h>
#include <core/model/animationClip.h>

// Note: Writes the dofs that the clip animates over the pose, and leaves the others as they are. A key that never moves counts too. Each layer
// replaces the ones before it
void SampleClip( const AnimationClip& clip, double seconds, AnimationPose& pose );
