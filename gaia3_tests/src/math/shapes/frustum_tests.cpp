#include "testAsserts.h"

#include <gtest/gtest.h>

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/shapes/frustum.h>
#include <math/topology/box.h>

#include <math.h>

namespace
{

// Note: A right angle across, square, from 1 to 10 along -Z
Matrix44 MakeProjection()
{
	return MakePerspective( ToRadians( 90.0f ), 1.0f, 1.0f, 10.0f );
}

bool IsInside( const Frustum& frustum, const Vec3& point )
{
	for( const Plane& plane : frustum.planes )
	{
		if( plane.GetSignedDistance( point ) < 0.0f )
			return false;
	}
	return true;
}
} // namespace

TEST( FrustumTests, TheDefaultIsTheCubeFromMinusOneToOne )
{
	const Frustum frustum;
	Vec3          expected[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( Vec3( -1.0f, -1.0f, -1.0f ), Vec3( 1.0f, 1.0f, 1.0f ), expected );
	for( u32 i = 0; i < Frustum::kCornerCount; ++i )
	{
		EXPECT_TRUE( IsClose( frustum.corners[i], expected[i], 1e-6f ) ) << i;
	}

	EXPECT_TRUE( IsClose( frustum.GetLeft().normal, Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_FLOAT_EQ( frustum.GetLeft().distance, -1.0f );
	EXPECT_TRUE( IsClose( frustum.GetRight().normal, Vec3( -1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsInside( frustum, Vec3::V_Zero ) );
	EXPECT_FALSE( IsInside( frustum, Vec3( 1.5f, 0.0f, 0.0f ) ) );
}

TEST( FrustumTests, APerspectivesCornersSpreadFromNearToFar )
{
	const Frustum frustum( MakeProjection() );

	// Note: The near face first, at z -1 and as wide as it is far, then the far face ten times as wide
	for( u32 i = 0; i < 4; ++i )
	{
		EXPECT_NEAR( frustum.corners[i].z, -1.0f, 1e-4f ) << i;
		EXPECT_NEAR( fabsf( frustum.corners[i].x ), 1.0f, 1e-4f ) << i;
		EXPECT_NEAR( fabsf( frustum.corners[i].y ), 1.0f, 1e-4f ) << i;
	}
	for( u32 i = 4; i < 8; ++i )
	{
		EXPECT_NEAR( frustum.corners[i].z, -10.0f, 1e-3f ) << i;
		EXPECT_NEAR( fabsf( frustum.corners[i].x ), 10.0f, 1e-3f ) << i;
		EXPECT_NEAR( fabsf( frustum.corners[i].y ), 10.0f, 1e-3f ) << i;
	}

	// Note: Every corner is on or inside every plane
	for( const Vec3& corner : frustum.corners )
	{
		for( const Plane& plane : frustum.planes )
		{
			EXPECT_GT( plane.GetSignedDistance( corner ), -1e-3f );
		}
	}
}

TEST( FrustumTests, ThePlanesFaceInward )
{
	const Frustum frustum( MakeProjection() );
	for( const Plane& plane : frustum.planes )
	{
		EXPECT_NEAR( plane.normal.Length(), 1.0f, 1e-6f );
	}

	EXPECT_TRUE( IsInside( frustum, Vec3( 0.0f, 0.0f, -5.0f ) ) );
	EXPECT_TRUE( IsInside( frustum, Vec3( 4.0f, -4.0f, -5.0f ) ) );
	EXPECT_LT( frustum.GetNear().GetSignedDistance( Vec3( 0.0f, 0.0f, -0.5f ) ), 0.0f );
	EXPECT_LT( frustum.GetFar().GetSignedDistance( Vec3( 0.0f, 0.0f, -11.0f ) ), 0.0f );
	EXPECT_LT( frustum.GetRight().GetSignedDistance( Vec3( 6.0f, 0.0f, -5.0f ) ), 0.0f );
	EXPECT_LT( frustum.GetLeft().GetSignedDistance( Vec3( -6.0f, 0.0f, -5.0f ) ), 0.0f );
	EXPECT_LT( frustum.GetUp().GetSignedDistance( Vec3( 0.0f, 6.0f, -5.0f ) ), 0.0f );
	EXPECT_LT( frustum.GetDown().GetSignedDistance( Vec3( 0.0f, -6.0f, -5.0f ) ), 0.0f );
	EXPECT_FALSE( IsInside( frustum, Vec3( 0.0f, 0.0f, 5.0f ) ) );

	// Note: The near plane is z -1 facing away from the camera, the far plane z -10 facing it
	EXPECT_NEAR( frustum.GetNear().GetSignedDistance( Vec3( 0.0f, 0.0f, -1.0f ) ), 0.0f, 1e-4f );
	EXPECT_NEAR( frustum.GetFar().GetSignedDistance( Vec3( 0.0f, 0.0f, -10.0f ) ), 0.0f, 1e-3f );
}

TEST( FrustumTests, MovingTheFrustumMatchesMovingTheCamera )
{
	// Note: A camera at z 5 sees through the inverse of its place, so the frustum is the camera's one moved there
	const Matrix44 place = MakeTranslation( Vec3( 0.0f, 0.0f, 5.0f ) ) * GetMatrix44FromEuler( Vec3( 0.0f, 30.0f, 0.0f ), EulerOrder::XYZ );
	const Frustum  seen( MakeProjection() * Inverse( place ) );
	const Frustum  moved = Frustum( MakeProjection() ).Transformed( place );

	for( u32 i = 0; i < Frustum::kCornerCount; ++i )
	{
		EXPECT_TRUE( IsClose( seen.corners[i], moved.corners[i], 1e-3f ) ) << i;
	}
	for( u32 i = 0; i < Frustum::kPlaneCount; ++i )
	{
		EXPECT_TRUE( IsClose( seen.planes[i].normal, moved.planes[i].normal, 1e-4f ) ) << i;
		EXPECT_NEAR( seen.planes[i].distance, moved.planes[i].distance, 1e-3f ) << i;
	}
}

TEST( FrustumTests, AMatrixWithNoInverseAsserts )
{
	// Note: Its first two rows are the same, so it has no inverse, yet each plane still has a direction
	Matrix44 flat;
	flat.SetRow( 1, flat.GetRow( 0 ) );

	ExpectAsserts expected( 1 );
	[[maybe_unused]] const Frustum frustum( flat );
}
