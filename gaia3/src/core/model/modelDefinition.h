#pragma once

#include <core/math/boundingBox.h>
#include <core/math/spatial/triangleBvh.h>
#include <core/model/animationClip.h>
#include <core/model/dofData.h>
#include <core/model/matrixPalette.h>
#include <core/model/skeletonData.h>

// A loaded model without anything to draw it. There is one per Model, shared by everything that uses it. Skeletons point to its bones
struct ModelDefinition
{
	// Note: In the model's space, without a pose
	BoundingBox bounds;
	TriangleBvh triangles;

	// Note: All of them are empty for a model that nothing moves
	SkeletonData      skeletonData;
	DofData           dofData;
	MatrixPaletteData palette;
	AnimationLibrary  animationLib;

	// Note: A pose that doesn't fit, like an empty one, isn't used
	bool Fits( const MatrixPalette& pose ) const;

	BoundingBox GetPosedBounds( const MatrixPalette& pose ) const;
};
