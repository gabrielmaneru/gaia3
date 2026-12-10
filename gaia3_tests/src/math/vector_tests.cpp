#include "testAsserts.h"

#include <gtest/gtest.h>

#include <math/mathDefines.h>
#include <math/mathHelpers.h>
#include <math/vector.h>
#include <math/vectorTransforms.h>

TEST( Vec2Tests, UnaryMinusAndEquality )
{
	const Vec2 a( 1.0f, -2.0f );
	const Vec2 b = -a;

	EXPECT_FLOAT_EQ( b.x, -1.0f );
	EXPECT_FLOAT_EQ( b.y, 2.0f );
	EXPECT_TRUE( a == Vec2( 1.0f, -2.0f ) );
	EXPECT_TRUE( a != b );
	EXPECT_TRUE( a != Vec2( 1.0f, 2.0f ) );
}

TEST( Vec2Tests, DefaultAndConstants )
{
	const Vec2 def;
	EXPECT_FLOAT_EQ( def.x, 0.0f );
	EXPECT_FLOAT_EQ( def.y, 0.0f );
	EXPECT_TRUE( def == Vec2::V_Zero );

	EXPECT_TRUE( Vec2::V_One == Vec2( 1.0f, 1.0f ) );
	EXPECT_TRUE( Vec2::V_Right == Vec2( 1.0f, 0.0f ) );
	EXPECT_TRUE( Vec2::V_Left == Vec2( -1.0f, 0.0f ) );
	EXPECT_TRUE( Vec2::V_Up == Vec2( 0.0f, 1.0f ) );
	EXPECT_TRUE( Vec2::V_Down == Vec2( 0.0f, -1.0f ) );
}

TEST( Vec3Tests, NamedDirectionsAreTheUnitAxes )
{
	EXPECT_TRUE( Vec3::V_Zero == Vec3( 0.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( Vec3::V_One == Vec3( 1.0f, 1.0f, 1.0f ) );
	EXPECT_TRUE( Vec3::V_Right == Vec3( 1.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( Vec3::V_Left == Vec3( -1.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( Vec3::V_Up == Vec3( 0.0f, 1.0f, 0.0f ) );
	EXPECT_TRUE( Vec3::V_Down == Vec3( 0.0f, -1.0f, 0.0f ) );

	// Note: The camera looks along -Z, so front is -Z and back is +Z
	EXPECT_TRUE( Vec3::V_Front == Vec3( 0.0f, 0.0f, -1.0f ) );
	EXPECT_TRUE( Vec3::V_Back == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( Vec3::V_Right.Cross( Vec3::V_Up ) == Vec3::V_Back );
}

TEST( Vec2Tests, AddSubtractMultiply )
{
	const Vec2 a( 1.0f, 2.0f );
	const Vec2 b( 4.0f, 6.0f );

	const Vec2 sum = a + b;
	EXPECT_FLOAT_EQ( sum.x, 5.0f );
	EXPECT_FLOAT_EQ( sum.y, 8.0f );

	const Vec2 diff = b - a;
	EXPECT_FLOAT_EQ( diff.x, 3.0f );
	EXPECT_FLOAT_EQ( diff.y, 4.0f );

	const Vec2 scaled = a * Scalar( 2.5f );
	EXPECT_FLOAT_EQ( scaled.x, 2.5f );
	EXPECT_FLOAT_EQ( scaled.y, 5.0f );

	Vec2 c = a;
	c += b;
	EXPECT_TRUE( c == sum );
	c -= b;
	EXPECT_TRUE( c == a );
	c *= Scalar( 2.5f );
	EXPECT_TRUE( c == scaled );
}

TEST( Vec2Tests, ComponentWiseMultiplyAssignAndConversions )
{
	Vec2       a( 2.0f, 3.0f );
	const Vec2 b( 5.0f, 6.0f );

	const Vec2 multiplied = a * b;
	EXPECT_FLOAT_EQ( multiplied.x, 10.0f );
	EXPECT_FLOAT_EQ( multiplied.y, 18.0f );

	a *= b;
	EXPECT_FLOAT_EQ( a.x, multiplied.x );
	EXPECT_FLOAT_EQ( a.y, multiplied.y );

	const Vec3 toVec3( Vec2( 1.0f, 2.0f ), 3.0f );
	EXPECT_TRUE( toVec3 == Vec3( 1.0f, 2.0f, 3.0f ) );

	const Vec3 toVec3DefaultZ( Vec2( 1.0f, 2.0f ) );
	EXPECT_FLOAT_EQ( toVec3DefaultZ.z, 0.0f );

	const Vec4 toVec4( Vec2( 1.0f, 2.0f ), 3.0f, 4.0f );
	EXPECT_TRUE( toVec4 == Vec4( 1.0f, 2.0f, 3.0f, 4.0f ) );

	const Vec4 toVec4Defaults( Vec2( 1.0f, 2.0f ) );
	EXPECT_FLOAT_EQ( toVec4Defaults.z, 0.0f );
	EXPECT_FLOAT_EQ( toVec4Defaults.w, 0.0f );
}

TEST( Vec2Tests, NormalizeInPlaceOrAsACopy )
{
	Vec2       v( 3.0f, 4.0f );
	const Vec2 copy = v;
	const Vec2 n    = Normalize( v );

	EXPECT_FLOAT_EQ( v.LengthSq(), 25.0f );
	EXPECT_NEAR( n.LengthSq(), 1.0f, 1e-5f );
	EXPECT_NEAR( n.x, 0.6f, 1e-6f );
	EXPECT_NEAR( n.y, 0.8f, 1e-6f );
	EXPECT_FLOAT_EQ( copy.x, v.x );
	EXPECT_FLOAT_EQ( copy.y, v.y );

	v.Normalize();
	EXPECT_NEAR( v.LengthSq(), 1.0f, 1e-5f );
}

TEST( Vec2Tests, NormalizingAZeroVectorAsserts )
{
	ExpectAsserts expected( 2 );
	Vec2          zero = Vec2::V_Zero;
	zero.Normalize();
	Normalize( Vec2::V_Zero );
}

TEST( Vec2Tests, IsClose )
{
	const Vec2 a( 1.0f, 2.0f );
	EXPECT_TRUE( IsClose( a, Vec2( 1.0f + 1e-7f, 2.0f - 1e-7f ), eps_6 ) );
	EXPECT_FALSE( IsClose( a, Vec2( 1.0f, 2.1f ), eps_6 ) );
	EXPECT_FALSE( IsClose( a, Vec2( 1.1f, 2.0f ), eps_6 ) );
}

TEST( Vec3Tests, UnaryMinusAndEquality )
{
	const Vec3 a( 1.0f, -2.0f, 3.0f );
	const Vec3 b = -a;

	EXPECT_FLOAT_EQ( b.x, -1.0f );
	EXPECT_FLOAT_EQ( b.y, 2.0f );
	EXPECT_FLOAT_EQ( b.z, -3.0f );
	EXPECT_TRUE( a == Vec3( 1.0f, -2.0f, 3.0f ) );
	EXPECT_TRUE( a != b );
}

TEST( Vec3Tests, AddSubtractMultiply )
{
	const Vec3 a( 1.0f, 2.0f, 3.0f );
	const Vec3 b( 4.0f, 5.0f, 6.0f );

	const Vec3 sum = a + b;
	EXPECT_FLOAT_EQ( sum.x, 5.0f );
	EXPECT_FLOAT_EQ( sum.y, 7.0f );
	EXPECT_FLOAT_EQ( sum.z, 9.0f );

	const Vec3 diff = b - a;
	EXPECT_FLOAT_EQ( diff.x, 3.0f );
	EXPECT_FLOAT_EQ( diff.y, 3.0f );
	EXPECT_FLOAT_EQ( diff.z, 3.0f );

	const Vec3 scaled = a * Scalar( 2.5f );
	EXPECT_FLOAT_EQ( scaled.x, 2.5f );
	EXPECT_FLOAT_EQ( scaled.y, 5.0f );
	EXPECT_FLOAT_EQ( scaled.z, 7.5f );
}

TEST( Vec3Tests, ComponentWiseMultiplyAssignAndVec4Conversion )
{
	Vec3       a( 2.0f, 3.0f, 4.0f );
	const Vec3 b( 5.0f, 6.0f, 7.0f );

	const Vec3 multiplied = a * b;
	EXPECT_FLOAT_EQ( multiplied.x, 10.0f );
	EXPECT_FLOAT_EQ( multiplied.y, 18.0f );
	EXPECT_FLOAT_EQ( multiplied.z, 28.0f );

	a *= b;
	EXPECT_FLOAT_EQ( a.x, multiplied.x );
	EXPECT_FLOAT_EQ( a.y, multiplied.y );
	EXPECT_FLOAT_EQ( a.z, multiplied.z );

	const Vec3 fromVec4( Vec4( 9.0f, 8.0f, 7.0f, 6.0f ) );
	EXPECT_FLOAT_EQ( fromVec4.x, 9.0f );
	EXPECT_FLOAT_EQ( fromVec4.y, 8.0f );
	EXPECT_FLOAT_EQ( fromVec4.z, 7.0f );
}

TEST( Vec3Tests, NormalizeInPlaceOrAsACopy )
{
	Vec3       v( 3.0f, 0.0f, 4.0f );
	const Vec3 copy = v;
	const Vec3 n    = Normalize( v );

	EXPECT_NEAR( n.LengthSq(), 1.0f, 1e-5f );
	EXPECT_FLOAT_EQ( copy.x, v.x );
	EXPECT_FLOAT_EQ( copy.y, v.y );
	EXPECT_FLOAT_EQ( copy.z, v.z );

	v.Normalize();
	EXPECT_NEAR( v.LengthSq(), 1.0f, 1e-5f );
}

TEST( Vec3Tests, NormalizingAZeroVectorAsserts )
{
	ExpectAsserts expected( 2 );
	Vec3          zero = Vec3::V_Zero;
	zero.Normalize();
	Normalize( Vec3::V_Zero );
}

TEST( Vec4Tests, NormalizingAZeroVectorAsserts )
{
	ExpectAsserts expected( 1 );
	Normalize( Vec4::V_Zero );
}

TEST( Vec4Tests, BasicOperationsAndNormalize )
{
	const Vec4 a( 1.0f, -2.0f, 3.0f, 4.0f );
	const Vec4 b( 2.0f, 3.0f, -1.0f, 0.5f );

	const Vec4 sum = a + b;
	EXPECT_FLOAT_EQ( sum.x, 3.0f );
	EXPECT_FLOAT_EQ( sum.y, 1.0f );
	EXPECT_FLOAT_EQ( sum.z, 2.0f );
	EXPECT_FLOAT_EQ( sum.w, 4.5f );

	Vec4       n( 0.0f, 3.0f, 4.0f, 0.0f );
	const Vec4 original = n;
	const Vec4 copyNorm = Normalize( n );
	EXPECT_NEAR( copyNorm.LengthSq(), 1.0f, 1e-5f );
	EXPECT_FLOAT_EQ( n.x, original.x );
	EXPECT_FLOAT_EQ( n.y, original.y );
	EXPECT_FLOAT_EQ( n.z, original.z );
	EXPECT_FLOAT_EQ( n.w, original.w );

	n.Normalize();
	EXPECT_NEAR( n.LengthSq(), 1.0f, 1e-5f );
}

TEST( Vec4Tests, EqualityUnaryAndComponentWiseMultiply )
{
	const Vec4 a( 1.0f, -2.0f, 3.0f, -4.0f );
	EXPECT_TRUE( a == Vec4( 1.0f, -2.0f, 3.0f, -4.0f ) );
	EXPECT_TRUE( a != Vec4( 1.0f, -2.0f, 3.0f, 4.0f ) );

	const Vec4 neg = -a;
	EXPECT_FLOAT_EQ( neg.x, -1.0f );
	EXPECT_FLOAT_EQ( neg.y, 2.0f );
	EXPECT_FLOAT_EQ( neg.z, -3.0f );
	EXPECT_FLOAT_EQ( neg.w, 4.0f );

	Vec4       lhs( 2.0f, 3.0f, 4.0f, 5.0f );
	const Vec4 rhs( 6.0f, 7.0f, 8.0f, 9.0f );

	const Vec4 multiplied = lhs * rhs;
	EXPECT_FLOAT_EQ( multiplied.x, 12.0f );
	EXPECT_FLOAT_EQ( multiplied.y, 21.0f );
	EXPECT_FLOAT_EQ( multiplied.z, 32.0f );
	EXPECT_FLOAT_EQ( multiplied.w, 45.0f );

	lhs *= rhs;
	EXPECT_FLOAT_EQ( lhs.x, multiplied.x );
	EXPECT_FLOAT_EQ( lhs.y, multiplied.y );
	EXPECT_FLOAT_EQ( lhs.z, multiplied.z );
	EXPECT_FLOAT_EQ( lhs.w, multiplied.w );

	const Vec4 fromVec3( Vec3( 2.0f, 4.0f, 6.0f ), 8.0f );
	EXPECT_FLOAT_EQ( fromVec3.x, 2.0f );
	EXPECT_FLOAT_EQ( fromVec3.y, 4.0f );
	EXPECT_FLOAT_EQ( fromVec3.z, 6.0f );
	EXPECT_FLOAT_EQ( fromVec3.w, 8.0f );
}

TEST( VectorTests, AScalarFillsEveryComponent )
{
	EXPECT_TRUE( Vec2( Scalar( 2.5f ) ) == Vec2( 2.5f, 2.5f ) );
	EXPECT_TRUE( Vec3( Scalar( -1.0f ) ) == Vec3( -1.0f, -1.0f, -1.0f ) );
	EXPECT_TRUE( Vec4( Scalar( 0.25f ) ) == Vec4( 0.25f, 0.25f, 0.25f, 0.25f ) );
}

TEST( VectorTests, DivideByAScalar )
{
	Vec2 v2( 6.0f, -3.0f );
	EXPECT_TRUE( v2 / Scalar( 3.0f ) == Vec2( 2.0f, -1.0f ) );
	v2 /= Scalar( -3.0f );
	EXPECT_TRUE( v2 == Vec2( -2.0f, 1.0f ) );

	Vec3 v3( 2.0f, 4.0f, -8.0f );
	EXPECT_TRUE( v3 / Scalar( 2.0f ) == Vec3( 1.0f, 2.0f, -4.0f ) );
	v3 /= Scalar( 4.0f );
	EXPECT_TRUE( v3 == Vec3( 0.5f, 1.0f, -2.0f ) );

	Vec4 v4( 1.0f, 2.0f, 3.0f, 4.0f );
	EXPECT_TRUE( v4 / Scalar( 0.5f ) == Vec4( 2.0f, 4.0f, 6.0f, 8.0f ) );
	v4 /= Scalar( 2.0f );
	EXPECT_TRUE( v4 == Vec4( 0.5f, 1.0f, 1.5f, 2.0f ) );
}

TEST( VectorTests, DividingByZeroAsserts )
{
	ExpectAsserts expected( 3 );
	Vec2( 1.0f, 1.0f ) / Scalar( 0.0f );
	Vec3( 1.0f, 1.0f, 1.0f ) / Scalar( 0.0f );
	Vec4( 1.0f, 1.0f, 1.0f, 1.0f ) / Scalar( 0.0f );
}

TEST( VectorTests, LengthIsTheSquareRootOfLengthSq )
{
	EXPECT_FLOAT_EQ( Vec2( 3.0f, -4.0f ).Length(), 5.0f );
	EXPECT_FLOAT_EQ( Vec3( 2.0f, 3.0f, -6.0f ).Length(), 7.0f );
	EXPECT_FLOAT_EQ( Vec4( 1.0f, 2.0f, 2.0f, 4.0f ).Length(), 5.0f );
	EXPECT_FLOAT_EQ( Vec2::V_Zero.Length(), 0.0f );
	EXPECT_FLOAT_EQ( Vec3::V_Zero.Length(), 0.0f );
	EXPECT_FLOAT_EQ( Vec4::V_Zero.Length(), 0.0f );
}

TEST( VectorTests, DistanceIsBetweenTwoPointsEitherWay )
{
	const Vec2 a2( 1.0f, 1.0f );
	const Vec2 b2( 4.0f, 5.0f );
	EXPECT_FLOAT_EQ( a2.Distance( b2 ), 5.0f );
	EXPECT_FLOAT_EQ( b2.Distance( a2 ), 5.0f );
	EXPECT_FLOAT_EQ( a2.DistanceSq( b2 ), 25.0f );
	EXPECT_FLOAT_EQ( a2.Distance( a2 ), 0.0f );

	const Vec3 a3( 1.0f, 2.0f, 3.0f );
	const Vec3 b3( 3.0f, 5.0f, 9.0f );
	EXPECT_FLOAT_EQ( a3.Distance( b3 ), 7.0f );
	EXPECT_FLOAT_EQ( b3.DistanceSq( a3 ), 49.0f );
	EXPECT_FLOAT_EQ( a3.DistanceSq( a3 ), 0.0f );

	const Vec4 b4( 1.0f, 2.0f, 2.0f, 4.0f );
	EXPECT_FLOAT_EQ( Vec4::V_Zero.Distance( b4 ), 5.0f );
	EXPECT_FLOAT_EQ( b4.DistanceSq( Vec4::V_Zero ), 25.0f );
}

TEST( VectorTests, DotAndCrossMembersMatchTheFreeFunctions )
{
	const Vec2 a2( 1.0f, 2.0f );
	const Vec2 b2( 3.0f, 4.0f );
	EXPECT_FLOAT_EQ( a2.Dot( b2 ), 11.0f );
	EXPECT_FLOAT_EQ( a2.Cross( b2 ), Cross( a2, b2 ) );
	EXPECT_FLOAT_EQ( Vec2::V_Right.Cross( Vec2::V_Up ), 1.0f );
	EXPECT_FLOAT_EQ( Vec2::V_Up.Cross( Vec2::V_Right ), -1.0f );

	const Vec3 a3( 1.0f, -2.0f, 3.0f );
	const Vec3 b3( 4.0f, 0.5f, -1.0f );
	EXPECT_FLOAT_EQ( a3.Dot( b3 ), Dot( a3, b3 ) );
	EXPECT_TRUE( a3.Cross( b3 ) == Cross( a3, b3 ) );
	EXPECT_TRUE( Vec3::V_Right.Cross( Vec3::V_Up ) == Vec3( 0.0f, 0.0f, 1.0f ) );

	const Vec4 a4( 1.0f, 0.0f, 0.0f, 5.0f );
	const Vec4 b4( 0.0f, 1.0f, 0.0f, 7.0f );
	EXPECT_FLOAT_EQ( a4.Dot( b4 ), 35.0f );
	EXPECT_TRUE( a4.Cross( b4 ) == Vec4( 0.0f, 0.0f, 1.0f, 0.0f ) );
}

TEST( VectorTransformsTests, CrossOfVec2IsTheZOfTheCrossIn3D )
{
	// Note: The signed area of the parallelogram they make, negative when b turns clockwise from a
	const Vec2 a( 2.0f, 0.0f );
	const Vec2 b( 1.0f, 3.0f );
	EXPECT_FLOAT_EQ( Cross( a, b ), 6.0f );
	EXPECT_FLOAT_EQ( Cross( b, a ), -6.0f );
	EXPECT_FLOAT_EQ( Cross( a, a * Scalar( -2.0f ) ), 0.0f );
	EXPECT_FLOAT_EQ( Cross( a, b ), Cross( Vec3( a ), Vec3( b ) ).z );
}

TEST( VectorTransformsTests, DotVec2 )
{
	const Vec2 xAxis = Vec2::V_Right;
	const Vec2 yAxis = Vec2::V_Up;
	const Vec2 a( 2.0f, 3.0f );
	const Vec2 b( -1.0f, 4.0f );

	EXPECT_FLOAT_EQ( Dot( xAxis, yAxis ), 0.0f );
	EXPECT_FLOAT_EQ( Dot( xAxis, xAxis ), 1.0f );
	EXPECT_FLOAT_EQ( Dot( a, b ), 10.0f );
}

TEST( VectorTransformsTests, CrossAndDotVec3 )
{
	const Vec3 xAxis( 1.0f, 0.0f, 0.0f );
	const Vec3 yAxis( 0.0f, 1.0f, 0.0f );
	const Vec3 zAxis( 0.0f, 0.0f, 1.0f );

	const Vec3 cross = Cross( xAxis, yAxis );
	EXPECT_FLOAT_EQ( cross.x, zAxis.x );
	EXPECT_FLOAT_EQ( cross.y, zAxis.y );
	EXPECT_FLOAT_EQ( cross.z, zAxis.z );

	EXPECT_FLOAT_EQ( Dot( xAxis, yAxis ), 0.0f );
	EXPECT_FLOAT_EQ( Dot( xAxis, xAxis ), 1.0f );
}

TEST( VectorTransformsTests, CrossAndDotVec4 )
{
	const Vec4 a( 1.0f, 0.0f, 0.0f, 10.0f );
	const Vec4 b( 0.0f, 1.0f, 0.0f, 20.0f );

	const Vec4 cross = Cross( a, b );
	EXPECT_FLOAT_EQ( cross.x, 0.0f );
	EXPECT_FLOAT_EQ( cross.y, 0.0f );
	EXPECT_FLOAT_EQ( cross.z, 1.0f );
	EXPECT_FLOAT_EQ( cross.w, 0.0f );

	EXPECT_FLOAT_EQ( Dot( a, b ), 200.0f );
}

TEST( VectorTests, OnlyAllZerosIsZero )
{
	EXPECT_TRUE( Vec2().IsZero() );
	EXPECT_FALSE( Vec2( 0.0f, 1e-30f ).IsZero() );
	EXPECT_TRUE( Vec3::V_Zero.IsZero() );
	EXPECT_FALSE( Vec3( 1e-30f, 0.0f, 0.0f ).IsZero() );
	EXPECT_TRUE( Vec4::V_Zero.IsZero() );
	EXPECT_FALSE( Vec4( 0.0f, 0.0f, 0.0f, 1.0f ).IsZero() );
}

TEST( VectorTests, AVectorTooShortToHaveADirectionNormalizesToZero )
{
	EXPECT_TRUE( NormalizeSafe( Vec2( 0.0f, 3.0f ) ) == Vec2( 0.0f, 1.0f ) );
	EXPECT_TRUE( NormalizeSafe( Vec2( 1e-7f, 0.0f ) ) == Vec2::V_Zero );
	EXPECT_TRUE( NormalizeSafe( Vec3( 0.0f, 3.0f, 0.0f ) ) == Vec3( 0.0f, 1.0f, 0.0f ) );
	EXPECT_TRUE( NormalizeSafe( Vec3::V_Zero ) == Vec3::V_Zero );
	EXPECT_TRUE( NormalizeSafe( Vec4( 0.0f, 0.0f, 0.0f, -2.0f ) ) == Vec4( 0.0f, 0.0f, 0.0f, -1.0f ) );
	EXPECT_TRUE( NormalizeSafe( Vec4::V_Zero ) == Vec4::V_Zero );
}

TEST( VectorTests, AVectorTooShortToHaveADirectionCanNormalizeToAFallback )
{
	EXPECT_TRUE( NormalizeSafe( Vec2( 1e-7f, 0.0f ), Vec2::V_Up ) == Vec2::V_Up );
	EXPECT_TRUE( NormalizeSafe( Vec3::V_Zero, Vec3::V_Front ) == Vec3::V_Front );
	EXPECT_TRUE( NormalizeSafe( Vec3( 0.0f, 0.0f, 2.0f ), Vec3::V_Up ) == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( NormalizeSafe( Vec4::V_Zero, Vec4::V_One ) == Vec4::V_One );
}

TEST( VectorTransformsTests, AnglesTurnTheLookFromMinusZ )
{
	EXPECT_TRUE( IsClose( GetDirectionFromAngles( 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetDirectionFromAngles( 90.0f, 0.0f ), Vec3( -1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( GetDirectionFromAngles( 0.0f, 90.0f ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-6f ) );
	EXPECT_NEAR( GetDirectionFromAngles( 30.0f, -40.0f ).LengthSq(), 1.0f, 1e-5f );
}

TEST( VectorTransformsTests, PerpendicularAxesMakeARightHandedBasis )
{
	for( const Vec3& axis : { Vec3( 0.0f, 1.0f, 0.0f ), Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 0.0f, -1.0f, 0.0f ) } )
	{
		const Vec3 y = Normalize( axis );
		Vec3       x;
		Vec3       z;
		GetPerpendicularAxes( axis, x, z );
		EXPECT_NEAR( x.LengthSq(), 1.0f, 1e-5f );
		EXPECT_NEAR( z.LengthSq(), 1.0f, 1e-5f );
		EXPECT_NEAR( Dot( x, y ), 0.0f, 1e-5f );
		EXPECT_NEAR( Dot( z, y ), 0.0f, 1e-5f );
		EXPECT_TRUE( IsClose( Cross( x, y ), z, 1e-5f ) );
	}
}

TEST( Vec2Tests, IndexingReadsAndWritesEachComponent )
{
	Vec2 v( 1.0f, 2.0f );
	EXPECT_FLOAT_EQ( v[0], 1.0f );
	EXPECT_FLOAT_EQ( v[1], 2.0f );
	v[1] = 5.0f;
	EXPECT_TRUE( v == Vec2( 1.0f, 5.0f ) );
}

TEST( Vec3Tests, IndexingReadsAndWritesEachComponent )
{
	Vec3 v( 1.0f, 2.0f, 3.0f );
	for( int i = 0; i < 3; ++i )
	{
		v[i] *= 2.0f;
	}
	EXPECT_TRUE( v == Vec3( 2.0f, 4.0f, 6.0f ) );

	const Vec3& constant = v;
	EXPECT_FLOAT_EQ( constant[2], 6.0f );
}

TEST( Vec4Tests, IndexingReadsAndWritesEachComponent )
{
	Vec4 v( 1.0f, 2.0f, 3.0f, 4.0f );
	EXPECT_FLOAT_EQ( v[3], 4.0f );
	v[0] = -1.0f;
	EXPECT_TRUE( v == Vec4( -1.0f, 2.0f, 3.0f, 4.0f ) );
}
