#include "testHelpers.h"

#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/shapes/convexHull.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>

#include <algorithm>
#include <math.h>
#include <random>
#include <vector>

namespace
{
std::vector<Vec3> MakeBoxPoints( const Vec3& min, const Vec3& max )
{
	std::vector<Vec3> points( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( min, max, points.data() );
	return points;
}

float Random( std::mt19937& generator, float min, float max )
{
	return std::uniform_real_distribution<float>( min, max )( generator );
}

std::vector<Vec3> MakeCloud( std::mt19937& generator, u32 count, const Vec3& halfSize )
{
	std::vector<Vec3> points;
	for( u32 i = 0; i < count; ++i )
	{
		const float x = Random( generator, -halfSize.x, halfSize.x );
		const float y = Random( generator, -halfSize.y, halfSize.y );
		points.push_back( Vec3( x, y, Random( generator, -halfSize.z, halfSize.z ) ) );
	}
	return points;
}

float GetLargestSide( const ConvexHull& hull )
{
	const Vec3 size = hull.GetBounds().GetSize();
	return Max( Max( size.x, size.y ), size.z );
}

// Note: The hull is closed, every corner is behind every face, and each face turns left at all its corners
void ExpectConvex( const ConvexHull& hull )
{
	ASSERT_FALSE( hull.IsEmpty() );
	const HalfEdgeMesh& mesh      = hull.GetMesh();
	const float         tolerance = GetLargestSide( hull ) * 0.001f;
	EXPECT_EQ( mesh.GetCornerCount() + mesh.GetFaceCount(), mesh.GetEdgeCount() + 2 );
	for( const Vec3& corner : hull.GetCorners() )
	{
		EXPECT_LE( hull.GetSignedDistance( corner ), tolerance );
	}
	for( u32 face = 0; face < mesh.GetFaceCount(); ++face )
	{
		const std::vector<Vec3> points = mesh.GetFacePoints( face );
		const u64               count  = points.size();
		EXPECT_NEAR( hull.GetPlanes()[face].normal.Length(), 1.0f, 1e-4f );
		for( u64 i = 0; i < count; ++i )
		{
			const Vec3 before = NormalizeSafe( points[( i + 1 ) % count] - points[i] );
			const Vec3 after  = NormalizeSafe( points[( i + 2 ) % count] - points[( i + 1 ) % count] );
			EXPECT_GT( Dot( Cross( before, after ), hull.GetPlanes()[face].normal ), -0.01f );
		}
	}
	EXPECT_GT( hull.GetVolume(), 0.0f );
}
} // namespace

TEST( ConvexHullTests, ABoxHasSixFaces )
{
	const ConvexHull hull( MakeBoxPoints( Vec3( -1.0f, -2.0f, -3.0f ), Vec3( 1.0f, 2.0f, 3.0f ) ) );

	ExpectConvex( hull );
	EXPECT_EQ( hull.GetMesh().GetCornerCount(), 8u );
	EXPECT_EQ( hull.GetMesh().GetFaceCount(), 6u );
	EXPECT_NEAR( hull.GetVolume(), 48.0f, 1e-3f );
	EXPECT_NEAR( hull.GetSignedDistance( Vec3::V_Zero ), -1.0f, 1e-5f );
	EXPECT_NEAR( hull.GetSignedDistance( Vec3( 0.0f, 5.0f, 0.0f ) ), 3.0f, 1e-5f );
}

TEST( ConvexHullTests, ATurnedBoxFarAwayStillHasSixFaces )
{
	std::mt19937 generator( 3 );
	for( u32 i = 0; i < 200; ++i )
	{
		const float x        = Random( generator, -1.0f, 1.0f );
		const float y        = Random( generator, -1.0f, 1.0f );
		const float z        = Random( generator, -1.0f, 1.0f );
		const Quat  rotation = NormalizeSafe( Quat( x, y, z, Random( generator, -1.0f, 1.0f ) ) );

		std::vector<Vec3> points = MakeBoxPoints( Vec3( -0.5f, -0.1f, -1.0f ), Vec3( 0.5f, 0.1f, 1.0f ) );
		for( Vec3& point : points )
		{
			point = rotation.Rotate( point ) + Vec3( x, y, z ) * Scalar( 100.0f );
		}
		const ConvexHull hull( points );
		EXPECT_EQ( hull.GetMesh().GetCornerCount(), 8u );
		EXPECT_EQ( hull.GetMesh().GetFaceCount(), 6u );
	}
}

TEST( ConvexHullTests, PointsInsideOnFacesOnEdgesAndRepeatedChangeNothing )
{
	std::vector<Vec3> points;
	for( int x = 0; x <= 4; ++x )
	{
		for( int y = 0; y <= 4; ++y )
		{
			for( int z = 0; z <= 4; ++z )
			{
				points.insert( points.end(), 2, Vec3( static_cast<float>( x ), static_cast<float>( y ), static_cast<float>( z ) ) );
			}
		}
	}
	const ConvexHull hull( points );

	ExpectConvex( hull );
	EXPECT_EQ( hull.GetMesh().GetCornerCount(), 8u );
	EXPECT_EQ( hull.GetMesh().GetFaceCount(), 6u );
	EXPECT_NEAR( hull.GetVolume(), 64.0f, 1e-3f );
}

TEST( ConvexHullTests, RandomPointsAreAllInside )
{
	std::mt19937 generator( 7 );
	for( u32 i = 0; i < 100; ++i )
	{
		const float             x      = Random( generator, 0.01f, 2.0f );
		const float             y      = Random( generator, 0.01f, 2.0f );
		const std::vector<Vec3> points = MakeCloud( generator, 5 + i * 10, Vec3( x, y, Random( generator, 0.5f, 20.0f ) ) );
		const ConvexHull        hull( points );
		ExpectConvex( hull );

		const float tolerance = GetLargestSide( hull ) * 0.001f;
		for( const Vec3& point : points )
		{
			EXPECT_LE( hull.GetSignedDistance( point ), tolerance );
		}
	}
}

TEST( ConvexHullTests, RoundShapesWork )
{
	std::mt19937      generator( 11 );
	std::vector<Vec3> sphere;
	for( const Vec3& point : MakeCloud( generator, 3000, Vec3::V_One ) )
	{
		sphere.push_back( NormalizeSafe( point, Vec3::V_Up ) );
	}
	const ConvexHull ball( sphere );
	ExpectConvex( ball );
	EXPECT_NEAR( ball.GetVolume(), 4.18879f, 0.05f );

	// Note: A cylinder has two caps and one face for each side
	std::vector<Vec3> ring;
	constexpr u32     kSides = 24;
	for( u32 i = 0; i < kSides; ++i )
	{
		const float angle = ToRadians( 360.0f * static_cast<float>( i ) / kSides );
		ring.push_back( Vec3( cosf( angle ), 0.0f, sinf( angle ) ) );
		ring.push_back( Vec3( cosf( angle ), 1.0f, sinf( angle ) ) );
	}
	const ConvexHull cylinder( ring );
	ExpectConvex( cylinder );
	EXPECT_EQ( cylinder.GetMesh().GetFaceCount(), kSides + 2 );
	EXPECT_EQ( cylinder.GetMesh().GetCornerCount(), kSides * 2 );
}

TEST( ConvexHullTests, ALimitKeepsTheCornersThatMatterMost )
{
	std::mt19937            generator( 5 );
	const std::vector<Vec3> points = MakeCloud( generator, 2000, Vec3( 1.0f, 2.0f, 1.0f ) );

	float lastVolume = 0.0f;
	for( const u32 limit : { 4u, 8u, 16u, 32u, 64u } )
	{
		const ConvexHull hull( points, limit );
		ExpectConvex( hull );
		EXPECT_LE( hull.GetMesh().GetCornerCount(), limit );
		EXPECT_GT( hull.GetVolume(), lastVolume );
		lastVolume = hull.GetVolume();
	}
	EXPECT_GT( lastVolume, ConvexHull( points ).GetVolume() * 0.9f );
}

TEST( ConvexHullTests, PinnedPointsGoFirst )
{
	// Note: The points stick out so little that a hull with a limit would leave them out
	std::mt19937            generator( 9 );
	std::vector<Vec3>       points = { Vec3( 1.05f, 0.1f, 0.2f ), Vec3( -0.1f, -1.05f, 0.3f ), Vec3( 0.2f, 0.1f, 1.05f ) };
	const std::vector<Vec3> cloud  = MakeCloud( generator, 1000, Vec3::V_One );
	points.insert( points.end(), cloud.begin(), cloud.end() );

	const ConvexHull hull( points, 10, 3 );
	ExpectConvex( hull );
	for( u32 i = 0; i < 3; ++i )
	{
		EXPECT_NE( std::find( hull.GetCorners().begin(), hull.GetCorners().end(), points[i] ), hull.GetCorners().end() );
	}
}

TEST( ConvexHullTests, FlatPointsHaveNoHull )
{
	EXPECT_TRUE( ConvexHull( std::vector<Vec3>() ).IsEmpty() );
	EXPECT_TRUE( ConvexHull( std::vector<Vec3>{ Vec3::V_One } ).IsEmpty() );
	EXPECT_TRUE( ConvexHull( std::vector<Vec3>( 10, Vec3::V_One ) ).IsEmpty() );
	EXPECT_TRUE( ConvexHull( std::vector<Vec3>{ Vec3::V_Zero, Vec3::V_One, Vec3( 2.0f, 2.0f, 2.0f ), Vec3( 3.0f, 3.0f, 3.0f ) } ).IsEmpty() );
	EXPECT_TRUE( ConvexHull( std::vector<Vec3>{ Vec3::V_Zero, Vec3::V_Right, Vec3::V_Up, Vec3( 1.0f, 1.0f, 0.0f ), Vec3( 0.3f, 0.2f, 0.0f ) } ).IsEmpty() );
	EXPECT_EQ( ConvexHull().GetVolume(), 0.0f );
}

TEST( ConvexHullTests, TransformedMovesStretchesAndMirrors )
{
	const ConvexHull hull( MakeBoxPoints( Vec3::V_Zero, Vec3::V_One ) );
	const ConvexHull stretched = hull.Transformed( MakeTranslation( Vec3( 5.0f, 0.0f, 0.0f ) ) * MakeScale( Vec3( 2.0f, 3.0f, 1.0f ) ) );
	const ConvexHull mirrored  = hull.Transformed( MakeScale( Vec3( -2.0f, 3.0f, 1.0f ) ) );

	ExpectConvex( stretched );
	ExpectConvex( mirrored );
	EXPECT_NEAR( stretched.GetVolume(), 6.0f, 1e-4f );
	EXPECT_NEAR( mirrored.GetVolume(), 6.0f, 1e-4f );
	EXPECT_TRUE( IsClose( stretched.GetBounds().min, Vec3( 5.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( mirrored.GetBounds().min, Vec3( -2.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( ConvexHull().Transformed( Matrix44() ).IsEmpty() );
}

TEST( ConvexHullTests, FromFacesOnlyTakesConvexSolids )
{
	const ConvexHull              hull( MakeBoxPoints( Vec3::V_Zero, Vec3::V_One ) );
	std::vector<std::vector<u32>> faces;
	for( u32 face = 0; face < hull.GetMesh().GetFaceCount(); ++face )
	{
		faces.push_back( hull.GetMesh().GetFaceCorners( face ) );
	}
	EXPECT_NEAR( ConvexHull::FromFaces( hull.GetCorners(), faces ).GetVolume(), 1.0f, 1e-5f );

	// Note: A box with a corner pushed in, and then a box turned inside out
	std::vector<Vec3> dented = hull.GetCorners();
	dented[0]                = Vec3( 0.5f, 0.5f, 0.5f );
	EXPECT_TRUE( ConvexHull::FromFaces( dented, faces ).IsEmpty() );

	for( std::vector<u32>& face : faces )
	{
		std::reverse( face.begin(), face.end() );
	}
	EXPECT_TRUE( ConvexHull::FromFaces( hull.GetCorners(), faces ).IsEmpty() );
}
