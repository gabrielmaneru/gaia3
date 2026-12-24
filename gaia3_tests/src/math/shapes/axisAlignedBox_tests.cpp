#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/topology/box.h>

#include <math.h>

TEST( AxisAlignedBoxTests, ItReachesItsHalfSizeEachWayFromItsCenter )
{
	const AxisAlignedBox box( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 0.5f, 1.0f, 2.0f ) );
	EXPECT_TRUE( box.GetMin() == Vec3( 0.5f, 1.0f, 1.0f ) );
	EXPECT_TRUE( box.GetMax() == Vec3( 1.5f, 3.0f, 5.0f ) );

	// Note: Has the same corners as a BoundingBox, in the same order
	Vec3 expected[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( box.GetMin(), box.GetMax(), expected );
	Vec3 corners[AxisAlignedBox::kCornerCount];
	box.GetCorners( corners );
	for( u32 i = 0; i < AxisAlignedBox::kCornerCount; ++i )
	{
		EXPECT_TRUE( corners[i] == expected[i] ) << i;
	}

	EXPECT_TRUE( AxisAlignedBox().center == Vec3::V_Zero );
	EXPECT_TRUE( AxisAlignedBox().halfSize == Vec3::V_Zero );
}

TEST( AxisAlignedBoxTests, ItsReachIsHowFarItsFarthestCornerGoesAlongADirection )
{
	const AxisAlignedBox box( Vec3( 5.0f, -2.0f, 1.0f ), Vec3( 1.0f, 2.0f, 3.0f ) );
	EXPECT_FLOAT_EQ( box.GetReach( Vec3::V_Right ), 1.0f );
	EXPECT_FLOAT_EQ( box.GetReach( Vec3::V_Back ), 3.0f );
	EXPECT_FLOAT_EQ( box.GetReach( Vec3::V_Down ), 2.0f );

	Vec3 corners[AxisAlignedBox::kCornerCount];
	box.GetCorners( corners );
	for( const Vec3& direction : { Vec3( 1.0f, 1.0f, 0.0f ), Vec3( -0.3f, 0.5f, 0.8f ), Vec3( 2.0f, -1.0f, -3.0f ) } )
	{
		float farthest = 0.0f;
		for( const Vec3& corner : corners )
		{
			farthest = Max( farthest, ( corner - box.center ).Dot( direction ) );
		}
		EXPECT_NEAR( box.GetReach( direction ), farthest, 1e-5f );
	}
}

TEST( AxisAlignedBoxTests, ABoundingBoxGivesTheSameBox )
{
	BoundingBox bounds;
	bounds.Add( Vec3( -1.0f, 0.0f, 2.0f ) );
	bounds.Add( Vec3( 3.0f, 4.0f, 3.0f ) );

	const AxisAlignedBox box( bounds );
	EXPECT_TRUE( box.center == Vec3( 1.0f, 2.0f, 2.5f ) );
	EXPECT_TRUE( box.halfSize == Vec3( 2.0f, 2.0f, 0.5f ) );
	EXPECT_TRUE( box.GetMin() == bounds.min );
	EXPECT_TRUE( box.GetMax() == bounds.max );

	const AxisAlignedBox empty{ BoundingBox() };
	EXPECT_TRUE( empty.center == Vec3::V_Zero );
	EXPECT_TRUE( empty.halfSize == Vec3::V_Zero );
}

TEST( AxisAlignedBoxTests, MovingAndScalingKeepTheBoxExactly )
{
	const Matrix44       matrix = MakeTranslation( Vec3( 5.0f, -1.0f, 2.0f ) ) * MakeScale( Vec3( 2.0f, -3.0f, 0.5f ) );
	const AxisAlignedBox box( Vec3( 1.0f, 1.0f, 1.0f ), Vec3( 1.0f, 2.0f, 4.0f ) );
	const AxisAlignedBox moved = box.Transformed( matrix );

	// Note: A mirror swaps min and max, but the box is the same
	EXPECT_TRUE( IsClose( moved.center, Vec3( 7.0f, -4.0f, 2.5f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( moved.halfSize, Vec3( 2.0f, 6.0f, 2.0f ), 1e-6f ) );
}

TEST( AxisAlignedBoxTests, ATurnedBoxIsHeldByTheSmallestBoxAroundIt )
{
	const Matrix44       matrix = MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 20.0f, 45.0f, 60.0f ) ) ) * MakeScale( Vec3( 1.0f, 2.0f, 3.0f ) );
	const AxisAlignedBox box( Vec3( 0.5f, -1.0f, 0.0f ), Vec3( 1.0f, 0.5f, 2.0f ) );
	const AxisAlignedBox moved = box.Transformed( matrix );

	// Note: Gives the same as the bounding box of the transformed corners
	Vec3 corners[AxisAlignedBox::kCornerCount];
	box.GetCorners( corners );
	BoundingBox expected;
	for( const Vec3& corner : corners )
	{
		expected.Add( TransformPoint( matrix, corner ) );
	}
	EXPECT_TRUE( IsClose( moved.GetMin(), expected.min, 1e-5f ) );
	EXPECT_TRUE( IsClose( moved.GetMax(), expected.max, 1e-5f ) );
}

TEST( AxisAlignedBoxTests, AMatrixThatFlattensGivesAFlatBox )
{
	const AxisAlignedBox moved = AxisAlignedBox( Vec3::V_One, Vec3::V_One ).Transformed( MakeScale( Vec3( 1.0f, 0.0f, 1.0f ) ) );
	EXPECT_TRUE( moved.center == Vec3( 1.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( moved.halfSize == Vec3( 1.0f, 0.0f, 1.0f ) );
}
