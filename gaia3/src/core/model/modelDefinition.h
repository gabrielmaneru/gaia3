#pragma once

#include <core/math/boundingBox.h>
#include <core/math/spatial/triangleBvh.h>
#include <core/model/dofData.h>
#include <core/model/matrixPalette.h>
#include <core/model/skeletonAsset.h>
#include <core/model/skeletonData.h>

#include <string>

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

	// Note: The .skel that it shares with others. Without one, no .clips can move it
	std::string skeletonName;

	// Note: Finds the bones of that .skel in the model, so the clips know which ones they move. Returns the first thing that the model has different,
	// or an empty text. With a difference, no clip moves it
	std::string LinkSkeleton( const SkeletonHierarchy& hierarchy );

	// Note: A pose that doesn't fit, like an empty one, isn't used
	bool Fits( const MatrixPalette& pose ) const;

	BoundingBox GetPosedBounds( const MatrixPalette& pose ) const;
};
