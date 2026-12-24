#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/system/types.h>

// A box along the world's axes, with half its size along each. Unlike a BoundingBox, it is never empty
struct AxisAlignedBox
{
	static constexpr u32 kCornerCount = 8;

	AxisAlignedBox() = default;

	explicit AxisAlignedBox( const Vec3& _center, const Vec3& _halfSize )
	    : center( _center ), halfSize( _halfSize )
	{
	}

	// Note: An empty box gives one without size at the origin
	explicit AxisAlignedBox( const BoundingBox& box );

	Vec3 center;
	Vec3 halfSize;

	Vec3 GetMin() const { return center - halfSize; }
	Vec3 GetMax() const { return center + halfSize; }

	// Note: How far the box goes from its center along direction, which should have length 1
	float GetReach( const Vec3& direction ) const;

	// Note: In the order of BoxTopology
	void GetCorners( Vec3 outCorners[kCornerCount] ) const;

	// Note: The box around the transformed one. It is exact when it is moved or scaled, and larger when it is turned
	AxisAlignedBox Transformed( const Matrix44& matrix ) const;
};
