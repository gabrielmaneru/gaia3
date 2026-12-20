#pragma once

#include <animation/animation.h>
#include <animation/skeleton.h>
#include <gfx/model/matrixPalette.h>

// Note: With a clip at seconds, or at rest without one, for tests that have no Model to draw
inline Skeleton PoseTestSkeleton( const AnimationLibrary& library, const AnimationClip* clip, double seconds, const SkeletonData& data )
{
	SkeletonPose pose;
	library.Sample( clip, seconds, data, pose );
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
