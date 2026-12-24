#include "testAsserts.h"

#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/frustum.h>
#include <core/math/topology/box.h>

#include <math.h>

namespace
{

// Note: A square view of 90 degrees, from 1 to 10 along -Z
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

	// Note: The near face goes first, at z -1 and with a half size of 1. The far face is ten times larger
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

	// Note: The near plane is at z -1 and faces away from the camera, and the far plane is at z -10 and faces the camera
	EXPECT_NEAR( frustum.GetNear().GetSignedDistance( Vec3( 0.0f, 0.0f, -1.0f ) ), 0.0f, 1e-4f );
	EXPECT_NEAR( frustum.GetFar().GetSignedDistance( Vec3( 0.0f, 0.0f, -10.0f ) ), 0.0f, 1e-3f );
}

TEST( FrustumTests, MovingTheFrustumMatchesMovingTheCamera )
{
	// Note: The view of a camera is the inverse of its place, so the frustum has to be the one at the origin moved there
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
	// Note: Two of the rows are the same, so the matrix has no inverse, but each plane still has a direction
	Matrix44 flat;
	flat.SetRow( 1, flat.GetRow( 0 ) );

	ExpectAsserts expected( 1 );
	Frustum{ flat };
}
