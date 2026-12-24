#include <gtest/gtest.h>

#include <core/math/boundingBox.h>
#include <core/math/conversions.h>
#include <core/math/matrixTransforms.h>

#include <cfloat>
#include <math.h>

TEST( BoundingBoxTests, StartsEmpty )
{
	const BoundingBox box;

	EXPECT_TRUE( box.IsEmpty() );

	EXPECT_TRUE( box.min == Vec3( Scalar( FLT_MAX ) ) );
	EXPECT_TRUE( box.max == Vec3( Scalar( -FLT_MAX ) ) );
	EXPECT_TRUE( box.GetCenter() == Vec3::V_Zero );
	EXPECT_TRUE( box.GetSize() == Vec3::V_Zero );
	EXPECT_FLOAT_EQ( box.GetRadius(), 0.0f );
}

TEST( BoundingBoxTests, OnePointIsAnEmptySizedBox )
{
	BoundingBox box;
	box.Add( Vec3( 1.0f, 2.0f, 3.0f ) );

	EXPECT_FALSE( box.IsEmpty() );
	EXPECT_TRUE( box.GetCenter() == Vec3( 1.0f, 2.0f, 3.0f ) );
	EXPECT_TRUE( box.GetSize() == Vec3::V_Zero );
}

TEST( BoundingBoxTests, GrownHasAMarginOnEverySide )
{
	const BoundingBox box{ Vec3( -1.0f, 0.0f, 2.0f ), Vec3( 1.0f, 3.0f, 4.0f ) };
	EXPECT_TRUE( box.Grown( 0.5f ).min == Vec3( -1.5f, -0.5f, 1.5f ) );
	EXPECT_TRUE( box.Grown( 0.5f ).max == Vec3( 1.5f, 3.5f, 4.5f ) );
	EXPECT_TRUE( BoundingBox().Grown( 0.5f ).IsEmpty() );
}

TEST( BoundingBoxTests, GrowsAroundEveryPoint )
{
	BoundingBox box;
	box.Add( Vec3( 1.0f, -2.0f, 0.0f ) );
	box.Add( Vec3( -3.0f, 4.0f, 2.0f ) );
	box.Add( Vec3( 0.0f, 0.0f, -2.0f ) );

	EXPECT_TRUE( box.min == Vec3( -3.0f, -2.0f, -2.0f ) );
	EXPECT_TRUE( box.max == Vec3( 1.0f, 4.0f, 2.0f ) );
	EXPECT_TRUE( box.GetCenter() == Vec3( -1.0f, 1.0f, 0.0f ) );
	EXPECT_TRUE( box.GetSize() == Vec3( 4.0f, 6.0f, 4.0f ) );

	// Note: sqrt( 16 + 36 + 16 ) / 2
	EXPECT_NEAR( box.GetRadius(), sqrtf( 68.0f ) * 0.5f, 1e-5f );
}

TEST( BoundingBoxTests, AddingBoxesSkipsEmptyOnes )
{
	BoundingBox first;
	first.Add( Vec3( 0.0f, 0.0f, 0.0f ) );
	first.Add( Vec3( 1.0f, 1.0f, 1.0f ) );

	BoundingBox second;
	second.Add( Vec3( 2.0f, -1.0f, 0.5f ) );

	BoundingBox merged;
	merged.Add( BoundingBox() );
	EXPECT_TRUE( merged.IsEmpty() );

	merged.Add( first );
	merged.Add( second );
	EXPECT_TRUE( merged.min == Vec3( 0.0f, -1.0f, 0.0f ) );
	EXPECT_TRUE( merged.max == Vec3( 2.0f, 1.0f, 1.0f ) );
}

TEST( BoundingBoxTests, ContainsPointsOnItsEdges )
{
	BoundingBox box;
	box.Add( Vec3( -1.0f, -1.0f, -1.0f ) );
	box.Add( Vec3( 1.0f, 1.0f, 1.0f ) );

	EXPECT_TRUE( box.Contains( Vec3( 1.0f, 0.0f, -1.0f ) ) );
	EXPECT_FALSE( box.Contains( Vec3( 1.1f, 0.0f, 0.0f ) ) );
	EXPECT_FALSE( BoundingBox().Contains( Vec3::V_Zero ) );
}

TEST( BoundingBoxTests, ATransformedBoxHoldsEveryMovedCorner )
{
	BoundingBox box;
	box.Add( Vec3( 0.0f, 0.0f, 0.0f ) );
	box.Add( Vec3( 2.0f, 1.0f, 1.0f ) );

	// Note: A quarter turn around Y takes +X to -Z
	const BoundingBox moved = box.Transformed( MakeTranslation( Vec3( 10.0f, 0.0f, 0.0f ) ) * GetMatrix44FromEuler( Vec3( 0.0f, 90.0f, 0.0f ), EulerOrder::XYZ ) );
	EXPECT_NEAR( moved.min.x, 10.0f, 1e-5f );
	EXPECT_NEAR( moved.max.x, 11.0f, 1e-5f );
	EXPECT_NEAR( moved.min.z, -2.0f, 1e-5f );
	EXPECT_NEAR( moved.max.z, 0.0f, 1e-5f );
	EXPECT_NEAR( moved.max.y, 1.0f, 1e-5f );

	EXPECT_TRUE( BoundingBox().Transformed( MakeTranslation( Vec3::V_One ) ).IsEmpty() );
}

TEST( BoundingBox2DTests, IsTheSameWhicheverWayItIsDragged )
{
	BoundingBox2D area;
	EXPECT_TRUE( area.IsEmpty() );

	area.Add( Vec2( 80.0f, 10.0f ) );
	area.Add( Vec2( 20.0f, 60.0f ) );
	EXPECT_FALSE( area.IsEmpty() );
	EXPECT_TRUE( area.min == Vec2( 20.0f, 10.0f ) );
	EXPECT_TRUE( area.max == Vec2( 80.0f, 60.0f ) );
	EXPECT_TRUE( area.GetCenter() == Vec2( 50.0f, 35.0f ) );
	EXPECT_TRUE( area.GetSize() == Vec2( 60.0f, 50.0f ) );
	EXPECT_TRUE( area.Contains( Vec2( 50.0f, 60.0f ) ) );
	EXPECT_FALSE( area.Contains( Vec2( 50.0f, 61.0f ) ) );
}

TEST( BoundingBox2DTests, AddingAreasSkipsEmptyOnes )
{
	BoundingBox2D first;
	first.Add( Vec2( 0.0f, 0.0f ) );
	BoundingBox2D second;
	second.Add( Vec2( -2.0f, 3.0f ) );

	BoundingBox2D merged;
	merged.Add( BoundingBox2D() );
	EXPECT_TRUE( merged.IsEmpty() );
	merged.Add( first );
	merged.Add( second );
	EXPECT_TRUE( merged.min == Vec2( -2.0f, 0.0f ) );
	EXPECT_TRUE( merged.max == Vec2( 0.0f, 3.0f ) );
}
