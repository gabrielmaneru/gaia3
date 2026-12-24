#include <gtest/gtest.h>

#include <core/math/geometry/helpers.h>
#include <core/math/mathHelpers.h>

TEST( GeometryHelpersTests, TheMeanAndCovarianceDescribeTheSpread )
{
	const std::vector<Vec3> points = { Vec3( -2.0f, 1.0f, 0.0f ), Vec3( 2.0f, 1.0f, 0.0f ), Vec3( 0.0f, 1.0f, -1.0f ), Vec3( 0.0f, 1.0f, 1.0f ) };
	const Vec3              mean   = GetMean( points );
	EXPECT_TRUE( IsClose( mean, Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );

	// Note: The average squared distance is 2 along X, 0.5 along Z and 0 along Y, and the axes don't depend on each other
	const Matrix33 covariance = GetCovariance( points, mean );
	EXPECT_TRUE( IsClose( covariance[0], Vec3( 2.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( covariance[1], Vec3::V_Zero, 1e-6f ) );
	EXPECT_TRUE( IsClose( covariance[2], Vec3( 0.0f, 0.0f, 0.5f ), 1e-6f ) );

	EXPECT_TRUE( GetMean( {} ) == Vec3::V_Zero );
	EXPECT_TRUE( IsClose( GetCovariance( {}, Vec3::V_Zero )[0], Vec3::V_Zero, 1e-6f ) );
}
