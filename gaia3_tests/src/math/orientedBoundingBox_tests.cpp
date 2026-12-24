#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/orientedBoundingBox.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>

#include <math.h>

namespace
{
Matrix33 MakeTurn()
{
	return GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 25.0f, 40.0f, -15.0f ) ) );
}

// Note: Two opposite directions are the same line
bool IsSameLine( const Vec3& a, const Vec3& b )
{
	return fabsf( fabsf( a.Dot( b ) ) - 1.0f ) < 1e-4f;
}

void ExpectRightHanded( const Matrix33& axes )
{
	EXPECT_NEAR( axes.Determinant(), 1.0f, 1e-4f );
	EXPECT_NEAR( axes.col[0].Dot( axes.col[1] ), 0.0f, 1e-4f );
	EXPECT_NEAR( axes.col[0].Dot( axes.col[2] ), 0.0f, 1e-4f );
	EXPECT_NEAR( axes.col[1].Dot( axes.col[2] ), 0.0f, 1e-4f );
}

void ExpectInside( const OrientedBox& box, const Vec3& point )
{
	const Vec3 offset = point - box.center;
	EXPECT_LE( fabsf( offset.Dot( box.axes.col[0] ) ), box.halfSize.x + 1e-4f );
	EXPECT_LE( fabsf( offset.Dot( box.axes.col[1] ) ), box.halfSize.y + 1e-4f );
	EXPECT_LE( fabsf( offset.Dot( box.axes.col[2] ) ), box.halfSize.z + 1e-4f );
}
} // namespace

TEST( OrientedBoundingBoxTests, AnEmptyBoxGivesABoxOfNoSize )
{
	const OrientedBoundingBox bounds;
	EXPECT_TRUE( bounds.IsEmpty() );

	const OrientedBox box = bounds.GetBox();
	EXPECT_TRUE( box.center == Vec3::V_Zero );
	EXPECT_TRUE( box.halfSize == Vec3::V_Zero );
}

TEST( OrientedBoundingBoxTests, APointGivesABoxOfNoSizeAroundIt )
{
	OrientedBoundingBox bounds;
	bounds.Add( Vec3( 1.0f, 2.0f, 3.0f ) );
	bounds.Add( Vec3( 1.0f, 2.0f, 3.0f ) );
	EXPECT_FALSE( bounds.IsEmpty() );

	const OrientedBox box = bounds.GetBox();
	EXPECT_TRUE( IsClose( box.center, Vec3( 1.0f, 2.0f, 3.0f ), 1e-6f ) );
	EXPECT_TRUE( box.halfSize == Vec3::V_Zero );
	ExpectRightHanded( box.axes );
}

TEST( OrientedBoundingBoxTests, ASegmentGivesItsLengthAndNoWidth )
{
	OrientedBoundingBox bounds;
	bounds.Add( Vec3( 0.0f, 0.0f, 0.0f ) );
	bounds.Add( Vec3( 2.0f, 2.0f, 0.0f ) );

	const OrientedBox box = bounds.GetBox();
	EXPECT_TRUE( IsClose( box.center, Vec3( 1.0f, 1.0f, 0.0f ), 1e-5f ) );
	EXPECT_NEAR( box.halfSize.x, sqrtf( 2.0f ), 1e-5f );
	EXPECT_NEAR( box.halfSize.y, 0.0f, 1e-5f );
	EXPECT_NEAR( box.halfSize.z, 0.0f, 1e-5f );
	EXPECT_TRUE( IsSameLine( box.axes.col[0], Normalize( Vec3( 1.0f, 1.0f, 0.0f ) ) ) );
	ExpectRightHanded( box.axes );
}

TEST( OrientedBoundingBoxTests, ATriangleIsFlatAlongItsNormal )
{
	const Matrix33 turn = MakeTurn();
	const Vec3     a    = turn * Vec3( 0.0f, 0.0f, 0.0f );
	const Vec3     b    = turn * Vec3( 4.0f, 0.0f, 0.0f );
	const Vec3     c    = turn * Vec3( 1.0f, 2.0f, 0.0f );

	OrientedBoundingBox bounds;
	bounds.Add( a );
	bounds.Add( b );
	bounds.Add( c );

	const OrientedBox box = bounds.GetBox();
	EXPECT_NEAR( box.halfSize.z, 0.0f, 1e-5f );
	EXPECT_GT( box.halfSize.y, 0.1f );
	EXPECT_TRUE( IsSameLine( box.axes.col[2], turn.col[2] ) );
	ExpectRightHanded( box.axes );
	for( const Vec3& point : { a, b, c } )
	{
		ExpectInside( box, point );
	}
}

TEST( OrientedBoundingBoxTests, ATurnedBoxsCornersGiveBackTheBox )
{
	const OrientedBox source( Vec3( 1.0f, -2.0f, 3.0f ), MakeTurn(), Vec3( 3.0f, 2.0f, 1.0f ) );
	Vec3              corners[OrientedBox::kCornerCount];
	source.GetCorners( corners );

	OrientedBoundingBox bounds;
	for( const Vec3& corner : corners )
	{
		bounds.Add( corner );
	}

	const OrientedBox box = bounds.GetBox();
	EXPECT_TRUE( IsClose( box.center, source.center, 1e-4f ) );
	EXPECT_TRUE( IsClose( box.halfSize, source.halfSize, 1e-4f ) );
	for( int axis = 0; axis < 3; ++axis )
	{
		EXPECT_TRUE( IsSameLine( box.axes.col[axis], source.axes.col[axis] ) ) << axis;
	}
	ExpectRightHanded( box.axes );
}

TEST( OrientedBoundingBoxTests, TheWorldsAxesAreKeptWhenTheyFitBetter )
{
	// Note: The points along the diagonal turn the spread that way, but the box along the world's axes is smaller
	OrientedBoundingBox bounds;
	for( float x : { -1.0f, 1.0f } )
	{
		for( float y : { -1.0f, 1.0f } )
		{
			for( float z : { -1.0f, 1.0f } )
			{
				bounds.Add( Vec3( x, y, z ) );
			}
		}
	}
	for( float t = -0.9f; t <= 0.9f; t += 0.1f )
	{
		bounds.Add( Vec3( t, t, t ) );
	}

	const OrientedBox box = bounds.GetBox();
	EXPECT_TRUE( IsClose( box.center, Vec3::V_Zero, 1e-5f ) );
	EXPECT_TRUE( IsClose( box.halfSize, Vec3::V_One, 1e-5f ) );
	for( int axis = 0; axis < 3; ++axis )
	{
		const Vec3& column = box.axes.col[axis];
		EXPECT_NEAR( Max( fabsf( column.x ), Max( fabsf( column.y ), fabsf( column.z ) ) ), 1.0f, 1e-5f ) << axis;
	}
	ExpectRightHanded( box.axes );
}

TEST( OrientedBoundingBoxTests, EveryPointIsInsideWithTheLargestSizeFirst )
{
	const Matrix33      turn = MakeTurn();
	OrientedBoundingBox bounds;
	for( int i = 0; i < 50; ++i )
	{
		const float step = static_cast<float>( i );
		bounds.Add( Vec3( 5.0f, -3.0f, 2.0f ) + turn * Vec3( 4.0f * sinf( step * 1.3f ), 2.0f * cosf( step * 0.7f ), 0.5f * sinf( step * 2.1f ) ) );
	}

	const OrientedBox box = bounds.GetBox();
	EXPECT_GE( box.halfSize.x, box.halfSize.y );
	EXPECT_GE( box.halfSize.y, box.halfSize.z );

	// Note: With only a few samples, the axes are close to the turn that made them but not equal
	EXPECT_GT( fabsf( box.axes.col[0].Dot( turn.col[0] ) ), 0.99f );
	ExpectRightHanded( box.axes );
	for( const Vec3& point : bounds.points )
	{
		ExpectInside( box, point );
	}
}

TEST( OrientedBoundingBoxTests, AddingABoxAddsItsPoints )
{
	OrientedBoundingBox first;
	first.Add( Vec3( 0.0f, 0.0f, 0.0f ) );
	first.Add( Vec3( 4.0f, 1.0f, 0.0f ) );
	OrientedBoundingBox second;
	second.Add( Vec3( 1.0f, 3.0f, 2.0f ) );

	OrientedBoundingBox all = first;
	all.Add( second );
	ASSERT_EQ( all.points.size(), 3u );

	OrientedBoundingBox together;
	for( const Vec3& point : all.points )
	{
		together.Add( point );
	}
	EXPECT_TRUE( IsClose( all.GetBox().center, together.GetBox().center, 1e-6f ) );
	EXPECT_TRUE( IsClose( all.GetBox().halfSize, together.GetBox().halfSize, 1e-6f ) );
	EXPECT_TRUE( all.points[2] == Vec3( 1.0f, 3.0f, 2.0f ) );
}
