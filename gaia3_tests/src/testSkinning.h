#pragma once

#include <gfx/model/matrixPalette.h>
#include <gfx/model/skeleton.h>

// Note: What a model component's PrepareDraw builds, for tests that have no Model to draw
inline SkeletonPose BuildTestPose( const Skeleton& skeleton, const MatrixPaletteData& palette )
{
	SkeletonPose pose;
	for( const MatrixPaletteData::Entry& entry : palette.entries )
	{
		pose.matrices.push_back( entry.bone < skeleton.GetBoneCount() ? skeleton.GetObjectMatrix( entry.bone ) * entry.offset : Matrix44() );
	}
	return pose;
}
