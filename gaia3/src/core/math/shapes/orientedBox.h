#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/system/types.h>

struct RigidTransform;

// A box with its own axes, which are the columns of a rotation, and half its size along each
struct OrientedBox
{
	static constexpr u32 kCornerCount = 8;

	OrientedBox() = default;

	explicit OrientedBox( const Vec3& _center, const Matrix33& _axes, const Vec3& _halfSize )
	    : center( _center ), axes( _axes ), halfSize( _halfSize )
	{
	}

	// Note: Along the world's axes. An empty box gives one without size at the origin
	explicit OrientedBox( const BoundingBox& box );

	Vec3     center;
	Matrix33 axes;
	Vec3     halfSize;

	// Note: How far the box goes from its center along direction, which should have length 1
	float GetReach( const Vec3& direction ) const;

	// Note: In the order of BoxTopology
	void GetCorners( Vec3 outCorners[kCornerCount] ) const;

	// Note: Takes the cube from -1 to 1 to this box
	Matrix44 GetMatrix() const
	{
		return Matrix44( axes[0] * Scalar( halfSize.x ),
		                 axes[1] * Scalar( halfSize.y ),
		                 axes[2] * Scalar( halfSize.z ),
		                 center );
	}

	// Note: Always holds the transformed box. A matrix that skews makes it larger, as its axes stay at right angles. Asserts that the matrix is
	// invertible
	OrientedBox Transformed( const Matrix44& matrix ) const;
	OrientedBox Transformed( const RigidTransform& transform ) const;
};
