#pragma once

#include <core/math/boundingBox.h>
#include <core/math/spatial/triangleBvh.h>
#include <core/model/animationClip.h>
#include <core/model/matrixPalette.h>
#include <core/model/skeletonData.h>

// What a model is once loaded, for whoever uses it without drawing it. Everything with the model shares the one of its
// Model, and skeletons point to its bones
struct ModelDefinition
{
	// Note: In model space, as built
	BoundingBox bounds;
	TriangleBvh triangles;

	// Note: All empty for a model nothing moves
	SkeletonData      skeletonData;
	MatrixPaletteData palette;
	AnimationLibrary  animationLib;

	// Note: One that doesn't, like an empty one, leaves the model as built
	bool Fits( const MatrixPalette& pose ) const;

	BoundingBox GetPosedBounds( const MatrixPalette& pose ) const;
};
