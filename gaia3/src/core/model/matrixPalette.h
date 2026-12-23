#pragma once

#include <core/math/boundingBox.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrix.h>
#include <core/model/skeleton.h>
#include <core/system/types.h>

#include <vector>

// The palette's matrices for one instance in its pose, which its skinned model is drawn with
struct MatrixPalette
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

	// Note: As built, so nothing has to be moved
	bool IsIdentity( float tolerance ) const
	{
		for( const Matrix44& matrix : matrices )
		{
			if( !IsClose( matrix, Matrix44(), tolerance ) )
				return false;
		}
		return true;
	}
};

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

	void GetPalette( const Skeleton& skeleton, MatrixPalette& outPalette ) const
	{
		outPalette.matrices.resize( entries.size() );
		for( u64 i = 0; i < entries.size(); ++i )
		{
			const Entry& entry     = entries[i];
			outPalette.matrices[i] = entry.bone < skeleton.GetBoneCount() ? skeleton.GetObjectMatrix( entry.bone ) * entry.offset : Matrix44();
		}
	}
};
