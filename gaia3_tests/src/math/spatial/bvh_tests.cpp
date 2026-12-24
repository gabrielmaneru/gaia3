#include <gtest/gtest.h>

#include "math/spatial/testBvh.h"

namespace
{
BoundingBox MakeBox( const Vec3& min, const Vec3& max )
{
	BoundingBox box;
	box.Add( min );
	box.Add( max );
	return box;
}

} // namespace

TEST( BvhTests, ASurfaceAreaIsTheBoxsSixFaces )
{
	EXPECT_FLOAT_EQ( TestBvh::GetSurfaceArea( BoundingBox() ), 0.0f );
	EXPECT_FLOAT_EQ( TestBvh::GetSurfaceArea( MakeBox( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 1.0f, 2.0f, 3.0f ) ) ), 0.0f );
	EXPECT_FLOAT_EQ( TestBvh::GetSurfaceArea( MakeBox( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 2.0f, 4.0f, 6.0f ) ) ), 2.0f * ( 1.0f * 2.0f + 2.0f * 3.0f + 3.0f * 1.0f ) );
}

TEST( BvhTests, AZeroCoordinateHasAHugeInverseInsteadOfInfinity )
{
	const Vec3 inverse = TestBvh::GetInverseDirection( Vec3( 0.5f, -0.25f, 0.0f ) );
	EXPECT_FLOAT_EQ( inverse.x, 2.0f );
	EXPECT_FLOAT_EQ( inverse.y, -4.0f );
	EXPECT_GT( inverse.z, 1e19f );
}

TEST( BvhTests, ARayEntersABoxWhereItCrossesTheLastFace )
{
	const BoundingBox box   = MakeBox( Vec3( 2.0f, -1.0f, -1.0f ), Vec3( 4.0f, 1.0f, 1.0f ) );
	float             entry = 0.0f;

	EXPECT_TRUE( TestBvh::RaycastBounds( Vec3::V_Zero, TestBvh::GetInverseDirection( Vec3::V_Right ), box, 10.0f, entry ) );
	EXPECT_FLOAT_EQ( entry, 2.0f );

	// Note: A ray that starts inside enters at 0. A box past the end of the ray or behind it isn't hit
	EXPECT_TRUE( TestBvh::RaycastBounds( Vec3( 3.0f, 0.0f, 0.0f ), TestBvh::GetInverseDirection( Vec3::V_Right ), box, 10.0f, entry ) );
	EXPECT_FLOAT_EQ( entry, 0.0f );
	EXPECT_FALSE( TestBvh::RaycastBounds( Vec3::V_Zero, TestBvh::GetInverseDirection( Vec3::V_Right ), box, 1.5f, entry ) );
	EXPECT_FALSE( TestBvh::RaycastBounds( Vec3( 5.0f, 0.0f, 0.0f ), TestBvh::GetInverseDirection( Vec3::V_Right ), box, 10.0f, entry ) );

	// Note: The ray goes along the plane of a face. It hits when it is inside the other faces, and misses when it is outside
	EXPECT_TRUE( TestBvh::RaycastBounds( Vec3( 0.0f, 1.0f, 0.0f ), TestBvh::GetInverseDirection( Vec3::V_Right ), box, 10.0f, entry ) );
	EXPECT_FALSE( TestBvh::RaycastBounds( Vec3( 0.0f, 1.5f, 0.0f ), TestBvh::GetInverseDirection( Vec3::V_Right ), box, 10.0f, entry ) );
}

TEST( BvhTests, BoxesOverlapWhenTheyShareAnyPointFacesIncluded )
{
	const BoundingBox box = MakeBox( Vec3::V_Zero, Vec3( 1.0f, 1.0f, 1.0f ) );
	EXPECT_TRUE( TestBvh::BoundsOverlap( box, MakeBox( Vec3( 0.5f, 0.5f, 0.5f ), Vec3( 2.0f, 2.0f, 2.0f ) ) ) );
	EXPECT_TRUE( TestBvh::BoundsOverlap( box, MakeBox( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 1.0f, 1.0f ) ) ) );
	EXPECT_FALSE( TestBvh::BoundsOverlap( box, MakeBox( Vec3( 1.1f, 0.0f, 0.0f ), Vec3( 2.0f, 1.0f, 1.0f ) ) ) );
	EXPECT_FALSE( TestBvh::BoundsOverlap( box, MakeBox( Vec3( 0.0f, 0.0f, -2.0f ), Vec3( 1.0f, 1.0f, -0.5f ) ) ) );
}
