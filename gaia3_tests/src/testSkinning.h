#pragma once

#include <core/animation/clipSampling.h>
#include <core/model/animationClip.h>
#include <core/model/matrixPalette.h>
#include <core/model/skeleton.h>

// Note: Poses the skeleton with the clip at that time, or at rest without a clip. For the tests without a Model
inline Skeleton PoseTestSkeleton( const AnimationClip* clip, double seconds, const SkeletonData& data )
{
	SkeletonPose pose;
	SampleClip( clip, seconds, data, pose );
	Skeleton skeleton;
	skeleton.SetData( data );
	skeleton.SetPose( pose );
	return skeleton;
}

inline MatrixPalette BuildTestPalette( const Skeleton& skeleton, const MatrixPaletteData& paletteData )
{
	MatrixPalette palette;
	paletteData.GetPalette( skeleton, palette );
	return palette;
}
