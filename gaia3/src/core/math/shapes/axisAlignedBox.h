#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/system/types.h>

// Note: A box along the world's axes, sized by its half size along each. Never empty, unlike a BoundingBox
struct AxisAlignedBox
{
	static constexpr u32 kCornerCount = 8;

	AxisAlignedBox() = default;

	explicit AxisAlignedBox( const Vec3& _center, const Vec3& _halfSize )
	    : center( _center ), halfSize( _halfSize )
	{
	}

	// Note: An empty box gives a box of no size at the origin
	explicit AxisAlignedBox( const BoundingBox& box );

	Vec3 center;
	Vec3 halfSize;

	Vec3 GetMin() const { return center - halfSize; }
	Vec3 GetMax() const { return center + halfSize; }

	// Note: How far it reaches from its center along direction, its half sizes along it. A distance for a unit direction
	float GetReach( const Vec3& direction ) const;

	// Note: Numbered like a BoundingBox's, see BoxTopology
	void GetCorners( Vec3 outCorners[kCornerCount] ) const;

	// Note: The box around the transformed one, exact for moves and scales, larger once turned
	AxisAlignedBox Transformed( const Matrix44& matrix ) const;
};
