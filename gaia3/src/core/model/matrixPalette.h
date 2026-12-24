#pragma once

#include <core/math/boundingBox.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrix.h>
#include <core/model/skeleton.h>
#include <core/system/types.h>

#include <vector>

// The matrices of a skinned model in a pose, to draw one instance of it
struct MatrixPalette
{
	std::vector<Matrix44> matrices;

	bool IsEmpty() const { return matrices.empty(); }
	void Clear() { matrices.clear(); }

	// Note: Holds every vertex of bounds in this pose. A blend of points inside a box is also inside it, so the box around the corners moved by
	// every matrix is enough
	BoundingBox GetPosedBounds( const BoundingBox& bounds ) const
	{
		BoundingBox posed;
		for( const Matrix44& matrix : matrices )
		{
			posed.Add( bounds.Transformed( matrix ) );
		}
		return posed;
	}

	// Note: Whether the pose doesn't move anything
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

// Which bone moves each group of vertices of a model. The matrix of an entry is the object matrix of its bone multiplied by its offset. There
// is an entry for each bone of a skin, and one for the vertices of each mesh that aren't skinned, so a rigid mesh on a bone also moves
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
