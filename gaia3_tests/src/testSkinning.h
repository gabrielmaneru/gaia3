#pragma once

#include <core/animation/clipSampling.h>
#include <core/model/animationClip.h>
#include <core/model/matrixPalette.h>
#include <core/model/skeleton.h>

// Note: The pose of every bone, at rest where the clip doesn't animate it
inline SkeletonPose GetClipPose( const AnimationClip& clip, double seconds, const SkeletonData& data )
{
	AnimationPose pose{ DofData( data ) };
	SampleClip( clip, seconds, pose );
	return pose.GetSkeletonPose();
}

// Note: The same for a ClipPlayer, a BlendPlayer or a Crossfade
template <typename Player>
SkeletonPose GetPlayerPose( const Player& player, const AnimationLibrary& library, const SkeletonData& data )
{
	AnimationPose pose{ DofData( data ) };
	player.WritePose( library, pose );
	return pose.GetSkeletonPose();
}

// Note: Poses the skeleton with the clip at that time, or at rest without a clip. For the tests without a Model
inline Skeleton PoseTestSkeleton( const AnimationClip* clip, double seconds, const SkeletonData& data )
{
	Skeleton skeleton;
	skeleton.SetData( data );
	skeleton.SetPose( clip != nullptr ? GetClipPose( *clip, seconds, data ) : data.GetRestPose() );
	return skeleton;
}

inline MatrixPalette BuildTestPalette( const Skeleton& skeleton, const MatrixPaletteData& paletteData )
{
	MatrixPalette palette;
	paletteData.GetPalette( skeleton, palette );
	return palette;
}
