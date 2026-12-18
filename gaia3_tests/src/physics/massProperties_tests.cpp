#include "testHelpers.h"

#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/shapes/convexHull.h>
#include <math/topology/box.h>
#include <math/vectorTransforms.h>
#include <physics/massProperties.h>

#include <vector>

namespace
{
ConvexHull MakeBox( const Vec3& min, const Vec3& max )
{
	std::vector<Vec3> points( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( min, max, points.data() );
	return ConvexHull( points );
}

// Note: How hard it is to turn around a direction, whatever its axes are
float GetInertiaAround( const MassProperties& mass, const Vec3& direction )
{
	const Vec3 local = mass.axes.Inverse().Rotate( direction );
	return Dot( local * local, mass.inertia );
}
} // namespace

TEST( MassPropertiesTests, ABoxMatchesTheKnownOnes )
{
	const MassProperties mass = GetMassProperties( { MakeBox( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 2.0f, 4.0f, 6.0f ) ) } );

	EXPECT_NEAR( mass.volume, 6.0f, 1e-4f );
	EXPECT_TRUE( IsClose( mass.centroid, Vec3( 1.5f, 3.0f, 4.5f ), 1e-4f ) );
	EXPECT_NEAR( GetInertiaAround( mass, Vec3::V_Right ), ( 4.0f + 9.0f ) / 12.0f, 1e-4f );
	EXPECT_NEAR( GetInertiaAround( mass, Vec3::V_Up ), ( 1.0f + 9.0f ) / 12.0f, 1e-4f );
	EXPECT_NEAR( GetInertiaAround( mass, Vec3::V_Back ), ( 1.0f + 4.0f ) / 12.0f, 1e-4f );
}

TEST( MassPropertiesTests, ATetrahedronMatchesTheKnownOnes )
{
	// Note: With a corner at the origin and the others 1 along each axis
	const MassProperties mass = GetMassProperties( { ConvexHull( { Vec3::V_Zero, Vec3::V_Right, Vec3::V_Up, Vec3::V_Back } ) } );

	EXPECT_NEAR( mass.volume, 1.0f / 6.0f, 1e-5f );
	EXPECT_TRUE( IsClose( mass.centroid, Vec3( 0.25f, 0.25f, 0.25f ), 1e-5f ) );
	EXPECT_NEAR( GetInertiaAround( mass, Vec3::V_Up ), 0.075f, 1e-5f );
}

TEST( MassPropertiesTests, TurningASolidOnlyTurnsItsAxes )
{
	const Quat           rotation = NormalizeSafe( Quat( 0.3f, -0.5f, 0.2f, 0.7f ) );
	const ConvexHull     box      = MakeBox( Vec3( -1.0f, -0.2f, -0.5f ), Vec3( 1.0f, 0.2f, 0.5f ) );
	const MassProperties straight = GetMassProperties( { box } );
	const MassProperties turned   = GetMassProperties( { box.Transformed( MakeTranslation( Vec3( 40.0f, 5.0f, 0.0f ) ) * MakeRotation( rotation ) ) } );

	EXPECT_NEAR( turned.volume, straight.volume, 1e-4f );
	EXPECT_TRUE( IsClose( turned.centroid, Vec3( 40.0f, 5.0f, 0.0f ), 1e-4f ) );
	EXPECT_TRUE( IsClose( turned.inertia, straight.inertia, 1e-3f ) );
	for( const Vec3& axis : { Vec3::V_Right, Vec3::V_Up, Vec3::V_Back } )
	{
		EXPECT_NEAR( GetInertiaAround( turned, rotation.Rotate( axis ) ), GetInertiaAround( straight, axis ), 1e-3f );
	}
}

TEST( MassPropertiesTests, PiecesCountAsOneSolid )
{
	const MassProperties whole  = GetMassProperties( { MakeBox( Vec3::V_Zero, Vec3( 3.0f, 1.0f, 2.0f ) ) } );
	const MassProperties pieces = GetMassProperties( { MakeBox( Vec3::V_Zero, Vec3( 1.0f, 1.0f, 2.0f ) ), MakeBox( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 3.0f, 1.0f, 2.0f ) ) } );

	EXPECT_NEAR( pieces.volume, whole.volume, 1e-4f );
	EXPECT_TRUE( IsClose( pieces.centroid, whole.centroid, 1e-4f ) );
	EXPECT_TRUE( IsClose( pieces.inertia, whole.inertia, 1e-4f ) );
}

TEST( MassPropertiesTests, NothingHasNoVolume )
{
	const MassProperties mass = GetMassProperties( { ConvexHull() } );

	EXPECT_EQ( mass.volume, 0.0f );
	EXPECT_TRUE( mass.centroid == Vec3::V_Zero );
	EXPECT_GT( mass.inertia.x, 0.0f );
}
