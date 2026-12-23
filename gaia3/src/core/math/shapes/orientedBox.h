#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/system/types.h>

struct RigidTransform;

// Note: A box turned to its own axes, the columns of a rotation, sized by its half size along each
struct OrientedBox
{
	static constexpr u32 kCornerCount = 8;

	OrientedBox() = default;

	explicit OrientedBox( const Vec3& _center, const Matrix33& _axes, const Vec3& _halfSize )
	    : center( _center ), axes( _axes ), halfSize( _halfSize )
	{
	}

	// Note: The world's axes, an empty box gives a box of no size at the origin
	explicit OrientedBox( const BoundingBox& box );

	Vec3     center;
	Matrix33 axes;
	Vec3     halfSize;

	// Note: How far it reaches from its center along direction, its half sizes along it. A distance for a unit direction
	float GetReach( const Vec3& direction ) const;

	// Note: Numbered like a BoundingBox's, see BoxTopology
	void GetCorners( Vec3 outCorners[kCornerCount] ) const;

	// Note: Takes the box from -1 to 1 on each axis to this one
	Matrix44 GetMatrix() const
	{
		return Matrix44( axes[0] * Scalar( halfSize.x ),
		                 axes[1] * Scalar( halfSize.y ),
		                 axes[2] * Scalar( halfSize.z ),
		                 center );
	}

	// Note: Holds the transformed box. A stretch that skews it grows it instead, so the axes stay at right angles.
	// Asserts the matrix doesn't flatten space
	OrientedBox Transformed( const Matrix44& matrix ) const;
	OrientedBox Transformed( const RigidTransform& transform ) const;
};
