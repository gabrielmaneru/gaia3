#include <gtest/gtest.h>

#include <core/math/geometry/boundingVolume.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>

#include <math.h>

namespace
{
using MakeSphere = Sphere ( * )( const std::vector<Vec3>& );

struct Method
{
	const char* name;
	MakeSphere  make;

	// Note: How much larger than the smallest sphere the result can be for these points
	float slack;
};

const Method kMethods[] = { { "box center", GetSphereBoxCenter, 1.25f },
                            { "Ritter", GetSphereRitter, 1.25f },
                            { "principal axis", GetSpherePrincipalAxis, 1.2f },
                            { "iterative", GetSphereIterative, 1.2f } };

// Note: A value from -1 to 1, which is always the same for the same i
float GetSample( int i )
{
	return sinf( static_cast<float>( i ) * 12.9898f + 78.233f );
}

// Note: The corners of a cube and some points inside, so the smallest sphere touches the corners, at sqrt( 3 )
std::vector<Vec3> MakeCube()
{
	std::vector<Vec3> points;
	for( int i = 0; i < 200; ++i )
	{
		points.push_back( Vec3( GetSample( i * 3 ), GetSample( i * 3 + 1 ), GetSample( i * 3 + 2 ) ) );
	}
	for( int corner = 0; corner < 8; ++corner )
	{
		points.insert( points.begin() + corner * 20, Vec3( corner & 1 ? 1.0f : -1.0f, corner & 2 ? 1.0f : -1.0f, corner & 4 ? 1.0f : -1.0f ) );
	}
	return points;
}

// Note: Goes from -4 to 4 along X, with points around that line within 3.5, so the smallest sphere has a radius of 4. Then it is turned away
// from the world's axes
std::vector<Vec3> MakeThinCloud()
{
	std::vector<Vec3> points = { Vec3( -4.0f, 0.0f, 0.0f ), Vec3( 4.0f, 0.0f, 0.0f ) };
	for( int i = 0; i < 200; ++i )
	{
		points.push_back( Vec3( GetSample( i * 3 ) * 3.5f, GetSample( i * 3 + 1 ) * 0.2f, GetSample( i * 3 + 2 ) * 0.2f ) );
	}
	for( Vec3& point : points )
	{
		point = Vec3( point.x * 0.6f - point.y * 0.8f, point.x * 0.8f + point.y * 0.6f, point.z );
	}
	return points;
}

// Note: Points spread evenly over a sphere of radius 1, along a spiral. The smallest sphere is almost that one
std::vector<Vec3> MakeSphereSurface()
{
	std::vector<Vec3> points;
	const int         count = 300;
	for( int i = 0; i < count; ++i )
	{
		const float y     = 1.0f - 2.0f * ( static_cast<float>( i ) + 0.5f ) / count;
		const float ring  = sqrtf( 1.0f - y * y );
		const float angle = static_cast<float>( i ) * 2.399963f;
		points.push_back( Vec3( cosf( angle ) * ring, y, sinf( angle ) * ring ) );
	}
	return points;
}

void ExpectHoldsAll( const Sphere& sphere, const std::vector<Vec3>& points )
{
	for( const Vec3& point : points )
	{
		ASSERT_LE( sphere.center.Distance( point ), sphere.radius * 1.0001f + 1e-5f );
	}
}

void ExpectNearTheSmallest( const std::vector<Vec3>& points, float smallest )
{
	for( const Method& method : kMethods )
	{
		SCOPED_TRACE( method.name );
		const Sphere sphere = method.make( points );
		ExpectHoldsAll( sphere, points );
		EXPECT_GE( sphere.radius, smallest * 0.999f );
		EXPECT_LE( sphere.radius, smallest * method.slack );
	}
}
} // namespace

TEST( BoundingVolumeTests, EveryMethodHoldsACubeNearItsSmallestSphere )
{
	ExpectNearTheSmallest( MakeCube(), sqrtf( 3.0f ) );
}

TEST( BoundingVolumeTests, EveryMethodHoldsAThinCloudNearItsSmallestSphere )
{
	ExpectNearTheSmallest( MakeThinCloud(), 4.0f );
}

TEST( BoundingVolumeTests, EveryMethodHoldsASphereSurfaceNearItsSmallestSphere )
{
	ExpectNearTheSmallest( MakeSphereSurface(), 0.99f );
}

TEST( BoundingVolumeTests, TheIterativeSphereIsNeverLargerThanRitters )
{
	for( const std::vector<Vec3>& points : { MakeCube(), MakeThinCloud(), MakeSphereSurface() } )
	{
		EXPECT_LE( GetSphereIterative( points ).radius, GetSphereRitter( points ).radius );
	}
}
TEST( BoundingVolumeTests, FewPointsGiveTheirExactSphere )
{
	for( const Method& method : kMethods )
	{
		SCOPED_TRACE( method.name );
		const Sphere none = method.make( {} );
		EXPECT_TRUE( none.center == Vec3::V_Zero );
		EXPECT_EQ( none.radius, 0.0f );

		const Sphere one = method.make( { Vec3( 1.0f, 2.0f, 3.0f ) } );
		EXPECT_TRUE( IsClose( one.center, Vec3( 1.0f, 2.0f, 3.0f ), 1e-6f ) );
		EXPECT_NEAR( one.radius, 0.0f, 1e-6f );

		const Sphere same = method.make( { Vec3::V_One, Vec3::V_One, Vec3::V_One } );
		EXPECT_NEAR( same.radius, 0.0f, 1e-6f );

		const Sphere two = method.make( { Vec3( 1.0f, 1.0f, 0.0f ), Vec3( -1.0f, -1.0f, 0.0f ) } );
		EXPECT_TRUE( IsClose( two.center, Vec3::V_Zero, 1e-5f ) );
		EXPECT_NEAR( two.radius, sqrtf( 2.0f ), 1e-5f );

		// Note: When the points are on a line, its ends give the sphere
		const Sphere line = method.make( { Vec3( 0.0f, 0.0f, 1.0f ), Vec3( 0.0f, 0.0f, 3.0f ), Vec3( 0.0f, 0.0f, 2.0f ) } );
		EXPECT_TRUE( IsClose( line.center, Vec3( 0.0f, 0.0f, 2.0f ), 1e-5f ) );
		EXPECT_NEAR( line.radius, 1.0f, 1e-5f );
	}
}

TEST( BoundingVolumeTests, ThePrincipalAxisBoxHoldsThePointsAlongTheirSpread )
{
	// Note: The cloud goes along (0.6, 0.8, 0), so that is almost its longest axis, with about 4 on each side. The points around the line tilt it
	// a bit
	const std::vector<Vec3> points = MakeThinCloud();
	const OrientedBox       box    = GetBoxPrincipalAxis( points );
	EXPECT_GT( fabsf( box.axes[0].Dot( Vec3( 0.6f, 0.8f, 0.0f ) ) ), 0.99f );
	EXPECT_NEAR( box.halfSize.x, 4.0f, 0.05f );
	EXPECT_GE( box.halfSize.y, box.halfSize.z );

	const Matrix33 toBox = Transpose( box.axes );
	for( const Vec3& point : points )
	{
		const Vec3 local = toBox * ( point - box.center );
		for( int axis = 0; axis < 3; ++axis )
		{
			ASSERT_LE( fabsf( local[axis] ), box.halfSize[axis] + 1e-4f );
		}
	}

	const OrientedBox none = GetBoxPrincipalAxis( {} );
	EXPECT_TRUE( none.center == Vec3::V_Zero );
	EXPECT_TRUE( none.halfSize == Vec3::V_Zero );
}
