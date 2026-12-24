#include "testHelpers.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/shapes/convexHull.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/massProperties.h>

#include <vector>

namespace
{
ConvexHull MakeBox( const Vec3& min, const Vec3& max )
{
	std::vector<Vec3> points( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( min, max, points.data() );
	return ConvexHull( points );
}

// Note: The inertia around a direction, for any axes of the mass properties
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
	// Note: A tetrahedron with a corner at the origin, and the others at 1 along each axis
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

TEST( MassPropertiesTests, ShapesCountAsOneSolid )
{
	const MassProperties whole  = GetMassProperties( { MakeBox( Vec3::V_Zero, Vec3( 3.0f, 1.0f, 2.0f ) ) } );
	const MassProperties shapes = GetMassProperties( { MakeBox( Vec3::V_Zero, Vec3( 1.0f, 1.0f, 2.0f ) ), MakeBox( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 3.0f, 1.0f, 2.0f ) ) } );

	EXPECT_NEAR( shapes.volume, whole.volume, 1e-4f );
	EXPECT_TRUE( IsClose( shapes.centroid, whole.centroid, 1e-4f ) );
	EXPECT_TRUE( IsClose( shapes.inertia, whole.inertia, 1e-4f ) );
}

// Note: The solids have different rotations, and some of them overlap
TEST( MassPropertiesTests, CombiningSolidsIsTheSameAsOneOfAllTheirShapes )
{
	std::vector<ConvexHull>     shapes;
	std::vector<MassProperties> solids;
	for( int i = 0; i < 4; ++i )
	{
		const float    turn     = static_cast<float>( i );
		const Quat     rotation = GetQuatFromEuler( Vec3( turn * 35.0f, turn * 80.0f, 20.0f ) );
		const Matrix44 place    = MakeTranslation( Vec3( turn * 0.8f, 3.0f - turn, turn * turn * 0.3f ) ) * MakeRotation( rotation );
		shapes.push_back( MakeBox( Vec3( -0.2f, -0.5f, -1.0f ), Vec3( 0.3f + turn * 0.2f, 0.5f, 1.0f ) ).Transformed( place ) );
		solids.push_back( GetMassProperties( { shapes.back() } ) );

		const MassProperties whole    = GetMassProperties( shapes );
		const MassProperties combined = CombineMassProperties( solids );
		EXPECT_NEAR( combined.volume, whole.volume, 1e-4f );
		EXPECT_TRUE( IsClose( combined.centroid, whole.centroid, 1e-4f ) );
		for( const Vec3& direction : { Vec3::V_Right, Vec3::V_Up, Vec3::V_Back, Normalize( Vec3( 1.0f, 1.0f, 0.0f ) ), Normalize( Vec3( 1.0f, -2.0f, 3.0f ) ) } )
		{
			EXPECT_NEAR( GetInertiaAround( combined, direction ), GetInertiaAround( whole, direction ), 1e-3f ) << i;
		}
	}
}

TEST( MassPropertiesTests, NothingHasNoVolume )
{
	const MassProperties mass = GetMassProperties( { ConvexHull() } );

	EXPECT_EQ( mass.volume, 0.0f );
	EXPECT_TRUE( mass.centroid == Vec3::V_Zero );
	EXPECT_GT( mass.inertia.x, 0.0f );
	EXPECT_EQ( CombineMassProperties( {} ).volume, 0.0f );
}
