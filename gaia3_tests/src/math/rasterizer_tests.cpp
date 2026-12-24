#include <gtest/gtest.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/rasterizer.h>
#include <core/math/topology/box.h>
#include <core/math/scaledTransform.h>
#include <core/math/vectorTransforms.h>

namespace
{
// Note: Without a camera, the space of the points is the clip space, so -0.5 and 0.5 are at 25 and 75 pixels
ScreenProjection MakeFlatProjection()
{
	ScreenProjection projection;
	projection.size = rect{ 100, 100 };
	return projection;
}

// Note: The camera is 6 units away, above and to the right. It sees three faces of a cube of 2 units, and doesn't see corner 0
ScreenProjection MakeCubeProjection( bool bOrthographic )
{
	const Vec3            look = Normalize( Vec3( -0.5f, -0.4f, -0.77f ) );
	const ScaledTransform camera( look * Scalar( -6.0f ), MakeLookAtQuat( look, Vec3::V_Up ), Vec3::V_One );

	ScreenProjection projection;
	projection.size                = rect{ 100, 100 };
	projection.modelView           = GetMatrix44FromScaledTransform( Inverse( camera ) );
	const Matrix44 lens            = bOrthographic ? MakeOrthographic( -3.0f, 3.0f, -3.0f, 3.0f, 0.1f, 100.0f ) : MakePerspective( ToRadians( 60.0f ), 1.0f, 0.1f, 100.0f );
	projection.modelViewProjection = lens * projection.modelView;
	return projection;
}
} // namespace

TEST( RasterizerTests, PointsLandOnThePixelsTheyCover )
{
	const ScreenProjection projection = MakeFlatProjection();

	Vec2 pixel;
	ASSERT_TRUE( projection.Project( Vec3( -0.5f, 0.5f, 0.0f ), pixel ) );
	EXPECT_TRUE( pixel == Vec2( 25.0f, 25.0f ) );
	ASSERT_TRUE( projection.Project( Vec3( 0.5f, -0.5f, 0.0f ), pixel ) );
	EXPECT_TRUE( pixel == Vec2( 75.0f, 75.0f ) );
}

TEST( RasterizerTests, PointsBehindTheCameraHaveNoPixel )
{
	ScreenProjection projection             = MakeFlatProjection();
	projection.modelViewProjection.col[3].w = -1.0f;

	Vec2 pixel;
	EXPECT_FALSE( projection.Project( Vec3( 0.0f, 0.0f, 0.0f ), pixel ) );
}

TEST( RasterizerTests, DepthIsTheDistanceAlongTheView )
{
	const ScreenProjection projection = MakeCubeProjection( false );
	const Vec3             look       = Normalize( Vec3( -0.5f, -0.4f, -0.77f ) );

	Vec2  pixel;
	float depth = 0.0f;
	ASSERT_TRUE( projection.Project( Vec3::V_Zero, pixel, depth ) );
	EXPECT_NEAR( depth, 6.0f, 1e-4f );
	EXPECT_TRUE( IsClose( pixel, Vec2( 50.0f, 50.0f ), 1e-3f ) );

	ASSERT_TRUE( projection.Project( look, pixel, depth ) );
	EXPECT_NEAR( depth, 7.0f, 1e-4f );
}

TEST( RasterizerTests, APixelsRayGoesBackThroughWhatItShows )
{
	for( const bool bOrthographic : { true, false } )
	{
		SCOPED_TRACE( bOrthographic ? "orthographic" : "perspective" );
		const ScreenProjection projection = MakeCubeProjection( bOrthographic );
		const Vec3             point( 1.0f, 1.0f, 1.0f );

		Vec2 pixel;
		ASSERT_TRUE( projection.Project( point, pixel ) );
		Vec3 origin;
		Vec3 direction;
		ASSERT_TRUE( projection.GetPixelRay( pixel, origin, direction ) );

		// Note: The point is on the ray, so the offset has no part to the side
		const Vec3 offset = point - origin;
		EXPECT_GT( Dot( offset, direction ), 0.0f );
		EXPECT_TRUE( IsClose( offset, direction * Scalar( Dot( offset, direction ) ), 1e-3f ) );
	}

	ScreenProjection flattened           = MakeFlatProjection();
	flattened.modelViewProjection.col[2] = Vec4( 0.0f, 0.0f, 0.0f, 0.0f );
	Vec3 origin;
	Vec3 direction;
	EXPECT_FALSE( flattened.GetPixelRay( Vec2( 50.0f, 50.0f ), origin, direction ) );
}

TEST( RasterizerTests, ADepthMapHidesWhatIsBehindTheNearestFaces )
{
	Vec3 corners[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( Vec3( -1.0f, -1.0f, -1.0f ), Vec3( 1.0f, 1.0f, 1.0f ), corners );
	const std::vector<Vec3> positions( std::begin( corners ), std::end( corners ) );
	std::vector<u32>        indices;
	for( const auto& triangle : BoxTopology::kTriangles )
	{
		indices.insert( indices.end(), { triangle[0], triangle[1], triangle[2] } );
	}

	BoundingBox2D screen;
	screen.Add( Vec2( 0.0f, 0.0f ) );
	screen.Add( Vec2( 100.0f, 100.0f ) );
	for( const bool bOrthographic : { true, false } )
	{
		SCOPED_TRACE( bOrthographic ? "orthographic" : "perspective" );
		const ScreenProjection projection = MakeCubeProjection( bOrthographic );
		DepthMap               depthMap;
		depthMap.Build( positions, indices, projection, screen );

		// Note: Corner 0, at -1 -1 -1, is the farthest from the camera
		for( u32 i = 0; i < BoxTopology::kVertexCount; ++i )
		{
			Vec2  pixel;
			float depth = 0.0f;
			ASSERT_TRUE( projection.Project( positions[i], pixel, depth ) );
			EXPECT_EQ( depthMap.IsVisible( pixel, depth, 1e-3f ), i != 0 ) << "corner " << i;
		}

		// Note: The three faces that look at the camera have two triangles each, and none has the hidden corner
		const std::vector<u32> seen = depthMap.GetSeenTriangles();
		EXPECT_EQ( seen.size(), 6u );
		for( const u32 triangle : seen )
		{
			EXPECT_TRUE( indices[triangle * 3] != 0 && indices[triangle * 3 + 1] != 0 && indices[triangle * 3 + 2] != 0 ) << "triangle " << triangle;
		}

		// Note: Outside of the map, nothing hides a point
		EXPECT_TRUE( depthMap.IsVisible( Vec2( -10.0f, -10.0f ), 1000.0f, 0.0f ) );
	}
}
