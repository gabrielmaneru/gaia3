#include "testAsserts.h"

#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/topology/box.h>

#include <math.h>

namespace
{
OrientedBox MakeTurnedBox()
{
	return OrientedBox( Vec3( 1.0f, 2.0f, 3.0f ), GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 30.0f, 45.0f, 10.0f ) ) ), Vec3( 1.0f, 2.0f, 0.5f ) );
}
} // namespace

TEST( OrientedBoxTests, ABoundingBoxKeepsTheWorldsAxes )
{
	BoundingBox box;
	box.Add( Vec3( -1.0f, 0.0f, 2.0f ) );
	box.Add( Vec3( 3.0f, 4.0f, 3.0f ) );

	const OrientedBox oriented( box );
	EXPECT_TRUE( oriented.center == Vec3( 1.0f, 2.0f, 2.5f ) );
	EXPECT_TRUE( oriented.halfSize == Vec3( 2.0f, 2.0f, 0.5f ) );
	EXPECT_TRUE( IsClose( Matrix44( oriented.axes ), Matrix44(), 0.0f ) );

	// Note: Has the same corners, in the same order
	Vec3 expected[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( box.min, box.max, expected );
	Vec3 corners[OrientedBox::kCornerCount];
	oriented.GetCorners( corners );
	for( u32 i = 0; i < OrientedBox::kCornerCount; ++i )
	{
		EXPECT_TRUE( IsClose( corners[i], expected[i], 1e-6f ) ) << i;
	}

	const OrientedBox empty{ BoundingBox() };
	EXPECT_TRUE( empty.center == Vec3::V_Zero );
	EXPECT_TRUE( empty.halfSize == Vec3::V_Zero );
}

TEST( OrientedBoxTests, ItsReachIsHowFarItsFarthestCornerGoesAlongADirection )
{
	const OrientedBox box( Vec3( 5.0f, -2.0f, 1.0f ), GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 30.0f, -20.0f, 70.0f ) ) ), Vec3( 1.0f, 2.0f, 3.0f ) );
	EXPECT_NEAR( box.GetReach( box.axes[0] ), 1.0f, 1e-5f );
	EXPECT_NEAR( box.GetReach( -box.axes[2] ), 3.0f, 1e-5f );

	Vec3 corners[OrientedBox::kCornerCount];
	box.GetCorners( corners );
	for( const Vec3& direction : { Vec3::V_Up, Vec3( -0.3f, 0.5f, 0.8f ), Vec3( 2.0f, -1.0f, -3.0f ) } )
	{
		float farthest = 0.0f;
		for( const Vec3& corner : corners )
		{
			farthest = Max( farthest, ( corner - box.center ).Dot( direction ) );
		}
		EXPECT_NEAR( box.GetReach( direction ), farthest, 1e-4f );
	}
}

TEST( OrientedBoxTests, ItsMatrixTakesTheUnitBoxToItsCorners )
{
	const OrientedBox box = MakeTurnedBox();
	Vec3              unit[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( Vec3( -1.0f, -1.0f, -1.0f ), Vec3( 1.0f, 1.0f, 1.0f ), unit );
	Vec3 corners[OrientedBox::kCornerCount];
	box.GetCorners( corners );

	for( u32 i = 0; i < OrientedBox::kCornerCount; ++i )
	{
		EXPECT_TRUE( IsClose( TransformPoint( box.GetMatrix(), unit[i] ), corners[i], 1e-5f ) ) << i;
	}

	// Note: Along every axis, each corner is at half the size from the center
	for( const Vec3& corner : corners )
	{
		const Vec3 offset = corner - box.center;
		EXPECT_NEAR( fabsf( offset.Dot( box.axes.col[0] ) ), box.halfSize.x, 1e-5f );
		EXPECT_NEAR( fabsf( offset.Dot( box.axes.col[1] ) ), box.halfSize.y, 1e-5f );
		EXPECT_NEAR( fabsf( offset.Dot( box.axes.col[2] ) ), box.halfSize.z, 1e-5f );
	}
}

TEST( OrientedBoxTests, MovingTurningAndAnEvenScaleKeepTheCornersExactly )
{
	const Matrix44    matrix = MakeTranslation( Vec3( -3.0f, 1.0f, 0.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 0.0f, 60.0f, 20.0f ) ) ) * MakeScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	const OrientedBox box    = MakeTurnedBox();
	const OrientedBox moved  = box.Transformed( matrix );
	EXPECT_TRUE( IsClose( moved.halfSize, box.halfSize * Scalar( 2.0f ), 1e-5f ) );

	Vec3 corners[OrientedBox::kCornerCount];
	box.GetCorners( corners );
	Vec3 movedCorners[OrientedBox::kCornerCount];
	moved.GetCorners( movedCorners );
	for( u32 i = 0; i < OrientedBox::kCornerCount; ++i )
	{
		EXPECT_TRUE( IsClose( movedCorners[i], TransformPoint( matrix, corners[i] ), 1e-4f ) ) << i;
	}
}

TEST( OrientedBoxTests, AStretchThatSkewsItGrowsItWithAxesAtRightAngles )
{
	// Note: A turned box that is stretched along the world's X isn't a box anymore, so the result is a larger one around it
	const Matrix44    matrix = MakeScale( Vec3( 3.0f, 1.0f, 1.0f ) );
	const OrientedBox box    = MakeTurnedBox();
	const OrientedBox moved  = box.Transformed( matrix );

	const Matrix33& axes = moved.axes;
	EXPECT_NEAR( axes.Determinant(), 1.0f, 1e-5f );
	EXPECT_NEAR( axes.col[0].Dot( axes.col[1] ), 0.0f, 1e-5f );
	EXPECT_NEAR( axes.col[0].Dot( axes.col[2] ), 0.0f, 1e-5f );
	EXPECT_NEAR( axes.col[1].Dot( axes.col[2] ), 0.0f, 1e-5f );

	Vec3 corners[OrientedBox::kCornerCount];
	box.GetCorners( corners );
	for( const Vec3& corner : corners )
	{
		const Vec3 offset = TransformPoint( matrix, corner ) - moved.center;
		EXPECT_LE( fabsf( offset.Dot( axes.col[0] ) ), moved.halfSize.x + 1e-4f );
		EXPECT_LE( fabsf( offset.Dot( axes.col[1] ) ), moved.halfSize.y + 1e-4f );
		EXPECT_LE( fabsf( offset.Dot( axes.col[2] ) ), moved.halfSize.z + 1e-4f );
	}
}

TEST( OrientedBoxTests, AMirrorKeepsTheAxesRightHanded )
{
	const OrientedBox moved = MakeTurnedBox().Transformed( MakeScale( Vec3( -1.0f, 1.0f, 1.0f ) ) );
	EXPECT_NEAR( moved.axes.Determinant(), 1.0f, 1e-5f );
	EXPECT_TRUE( IsClose( moved.halfSize, Vec3( 1.0f, 2.0f, 0.5f ), 1e-4f ) );
}

TEST( OrientedBoxTests, AMatrixThatFlattensAssertsAndKeepsTheBox )
{
	ExpectAsserts     expected( 1 );
	const OrientedBox box   = MakeTurnedBox();
	const OrientedBox moved = box.Transformed( MakeScale( Vec3( 1.0f, 1.0f, 0.0f ) ) );
	EXPECT_TRUE( moved.center == box.center );
	EXPECT_TRUE( moved.halfSize == box.halfSize );
}
