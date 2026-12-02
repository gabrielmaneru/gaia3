#include "testHelpers.h"

#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>

namespace
{
Vec3 Apply( const Matrix44& matrix, const Vec3& point )
{
	return Vec3( matrix * Vec4( point, 1.0f ) );
}

bool IsCloseMatrix( const Matrix44& a, const Matrix44& b, float epsilon )
{
	for( int column = 0; column < 4; ++column )
	{
		if( !IsClose( a.col[column], b.col[column], epsilon ) )
			return false;
	}
	return true;
}
} // namespace

TEST( MatrixTransformsTests, RotationOrdersTurnTheirFirstAxisFirst )
{
	// Note: XYZ takes Y to Z then Z to X, ZYX leaves Y then takes it to Z
	const Vec3 degrees( 90.0f, 90.0f, 0.0f );
	EXPECT_TRUE( IsClose( Apply( MakeEulerRotation( degrees, EulerOrder::XYZ ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Apply( MakeEulerRotation( degrees, EulerOrder::ZYX ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( MatrixTransformsTests, EulerAnglesComeBackInEveryRotationOrder )
{
	// Note: A quarter middle turn has many angles for the same rotation, so matrices are compared
	static constexpr int kAxesByOrder[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 2, 0 }, { 1, 0, 2 }, { 2, 0, 1 }, { 2, 1, 0 } };
	const float          turns[][3]         = { { 30.0f, -50.0f, 70.0f }, { -120.0f, 10.0f, 160.0f }, { 20.0f, 90.0f, 40.0f }, { 20.0f, -90.0f, 40.0f }, { 0.0f, 0.0f, 0.0f } };
	for( int index = 0; index < 6; ++index )
	{
		const EulerOrder order = static_cast<EulerOrder>( index );
		for( const auto& turn : turns )
		{
			float values[3]                = {};
			values[kAxesByOrder[index][0]] = turn[0];
			values[kAxesByOrder[index][1]] = turn[1];
			values[kAxesByOrder[index][2]] = turn[2];

			const Matrix44 rotation = MakeEulerRotation( Vec3( values[0], values[1], values[2] ), order );
			const Vec3     found    = GetEulerDegrees( rotation, order );
			EXPECT_TRUE( IsCloseMatrix( MakeEulerRotation( found, order ), rotation, 1e-4f ) ) << "order " << index << " turns " << turn[0] << ", " << turn[1] << ", " << turn[2];
		}
	}
}
