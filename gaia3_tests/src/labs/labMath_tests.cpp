#include <core/math/geometry/boundingVolume.h>
#include <labMath.h>

#include <gtest/gtest.h>

TEST( LabMathTests, TheSmallestValueIsTheOnlyOne )
{
	const std::vector<float> values = { 2.0f, 1.5f, 1.502f, 3.0f };
	EXPECT_FALSE( IsSmallestShown( values, 0 ) );
	EXPECT_TRUE( IsSmallestShown( values, 1 ) );
	EXPECT_FALSE( IsSmallestShown( values, 2 ) );
	EXPECT_FALSE( IsSmallestShown( values, 3 ) );
}

TEST( LabMathTests, EveryValueOfATieIsTheSmallest )
{
	const std::vector<float> values = { 1.9941f, 1.9943f, 2.1f, 1.9939f };
	EXPECT_TRUE( IsSmallestShown( values, 0 ) );
	EXPECT_TRUE( IsSmallestShown( values, 1 ) );
	EXPECT_FALSE( IsSmallestShown( values, 2 ) );
	EXPECT_TRUE( IsSmallestShown( values, 3 ) );
}

// Note: The box of these corners has its center at the middle, so no sphere can be smaller than the box center's
TEST( LabMathTests, TheBoxCenterSphereIsTheSmallestForTheEndsOfACross )
{
	const std::vector<Vec3>  points = { Vec3( -2.0f, 0.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ), Vec3( 0.0f, -1.0f, 0.0f ) };
	const std::vector<float> radii  = { GetSphereBoxCenter( points ).radius, GetSphereRitter( points ).radius, GetSphereIterative( points ).radius, 2.5f };
	EXPECT_NEAR( radii[0], 2.0f, 1e-5f );
	EXPECT_TRUE( IsSmallestShown( radii, 0 ) );
	EXPECT_FALSE( IsSmallestShown( radii, 3 ) );
}
