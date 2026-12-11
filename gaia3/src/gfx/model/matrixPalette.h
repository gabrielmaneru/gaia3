#pragma once

#include <core/types.h>
#include <math/boundingBox.h>
#include <math/matrix.h>

#include <vector>

// Which bone moves each group of a model's vertices, one per model resource: an entry's matrix is its bone's object
// matrix in the pose times its offset. A skin's bones each get an entry, and every drawn node one for its unskinned
// vertices, so a rigid mesh under a bone moves too
struct MatrixPaletteData
{
	static constexpr u32 kNoBone = ~0u;

	struct Entry
	{
		u32      bone = kNoBone;
		Matrix44 offset;
	};

	std::vector<Entry> entries;

	bool IsEmpty() const { return entries.empty(); }
};

// The palette's matrices for one instance in its pose, which its skinned model is drawn with
struct SkeletonPose
{
	std::vector<Matrix44> matrices;

	bool IsEmpty() const { return matrices.empty(); }
	void Clear() { matrices.clear(); }

	// Note: Holds every vertex of bounds once posed. Each matrix moves a vertex inside the box around its moved
	// bounds, and a blend of points inside a box stays inside it
	BoundingBox GetPosedBounds( const BoundingBox& bounds ) const
	{
		BoundingBox posed;
		for( const Matrix44& matrix : matrices )
		{
			posed.Add( bounds.Transformed( matrix ) );
		}
		return posed;
	}
};
