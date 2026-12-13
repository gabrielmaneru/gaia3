#include "colliderOperations.h"
#include "testAsserts.h"

#include <gfx/model/polygonPrimitives.h>
#include <gfx/model/utils/objFile.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <string>
#include <vector>

namespace
{
// Note: A lumpy potato, with many more corners than a collider takes
std::vector<Vec3> MakePotato()
{
	std::mt19937                          generator( 4 );
	std::uniform_real_distribution<float> random( -1.0f, 1.0f );
	std::vector<Vec3>                     points;
	for( u32 i = 0; i < 2000; ++i )
	{
		const float x         = random( generator );
		const float y         = random( generator );
		const Vec3  direction = NormalizeSafe( Vec3( x, y, random( generator ) ), Vec3::V_Up );
		points.push_back( direction * Vec3( 1.0f, 2.0f, 0.7f ) * Scalar( 1.0f + 0.05f * random( generator ) ) );
	}
	return ConvexHull( points ).GetCorners();
}

void ExpectConvex( const ConvexHull& hull )
{
	ASSERT_FALSE( hull.IsEmpty() );
	EXPECT_LE( hull.GetMesh().GetCornerCount(), ColliderOperations::kMaxCorners );
	EXPECT_GT( hull.GetVolume(), 0.0f );
	const Vec3 size = hull.GetBounds().GetSize();
	for( const Vec3& corner : hull.GetCorners() )
	{
		EXPECT_LE( hull.GetSignedDistance( corner ), Max( Max( size.x, size.y ), size.z ) * 0.001f );
	}
}

ColliderPiece MakePiece( const std::vector<Vec3>& points )
{
	ColliderPiece piece;
	piece.settings.maxCorners = 20;
	piece.hull                = ColliderOperations::Generate( points, piece.settings );
	return piece;
}
} // namespace

TEST( ColliderOperationsTests, FittingGoesFromInsideTheModelToAroundIt )
{
	const std::vector<Vec3> points = MakePotato();
	ColliderSettings        settings;
	for( const u32 maxCorners : { 4u, 8u, 16u, 32u, 64u } )
	{
		settings.maxCorners = maxCorners;
		settings.fit        = 0.0f;
		const float most    = ColliderOperations::FindFarthestPoint( ColliderOperations::Generate( points, settings ), points ).distance;
		EXPECT_GT( most, 0.0f );
		for( const float fit : { 0.0f, 0.25f, 0.5f, 0.75f, 1.0f } )
		{
			settings.fit          = fit;
			const ConvexHull hull = ColliderOperations::Generate( points, settings );
			ExpectConvex( hull );
			EXPECT_LE( hull.GetMesh().GetCornerCount(), maxCorners );
			EXPECT_LE( ColliderOperations::FindFarthestPoint( hull, points ).distance, most * ( 1.0f - fit ) + 0.002f ) << maxCorners << " corners, fit " << fit;
		}
	}
}

TEST( ColliderOperationsTests, MoreCornersAreCloser )
{
	const std::vector<Vec3> points = MakePotato();
	ColliderSettings        settings;
	settings.fit = 0.0f;
	float last   = 100.0f;
	for( const u32 maxCorners : { 4u, 8u, 16u, 32u, 64u } )
	{
		settings.maxCorners  = maxCorners;
		const float farthest = ColliderOperations::FindFarthestPoint( ColliderOperations::Generate( points, settings ), points ).distance;
		EXPECT_LT( farthest, last );
		last = farthest;
	}
	EXPECT_LT( last, 0.15f );
}

TEST( ColliderOperationsTests, AddingWhereItSticksOutTheMostBringsItCloser )
{
	const std::vector<Vec3> points = MakePotato();
	ColliderPiece           piece  = MakePiece( points );
	const float             before = ColliderOperations::FindFarthestPoint( piece.hull, points ).distance;
	for( u32 i = 0; i < 20; ++i )
	{
		const Vec3 point = ColliderOperations::FindFarthestPoint( piece.hull, points ).point;
		ASSERT_TRUE( ColliderOperations::AddCorner( piece, point ) );
		EXPECT_TRUE( ColliderOperations::HasCorner( piece.hull, point ) );
		EXPECT_TRUE( ColliderOperations::IsPinned( piece, point ) );
		ExpectConvex( piece.hull );
	}
	EXPECT_LT( ColliderOperations::FindFarthestPoint( piece.hull, points ).distance, before );

	// Note: Inside, and where there is one already
	const ConvexHull full = piece.hull;
	EXPECT_FALSE( ColliderOperations::AddCorner( piece, Vec3::V_Zero ) );
	EXPECT_FALSE( ColliderOperations::AddCorner( piece, piece.hull.GetCorners()[0] ) );
	EXPECT_TRUE( piece.hull.GetCorners() == full.GetCorners() );
}

TEST( ColliderOperationsTests, ThereIsALimitOfCorners )
{
	const std::vector<Vec3> points = MakePotato();
	ColliderPiece           piece;
	piece.settings.maxCorners = 1000;
	piece.settings.fit        = 0.0f;
	piece.hull                = ColliderOperations::Generate( points, piece.settings );
	ASSERT_EQ( piece.hull.GetMesh().GetCornerCount(), ColliderOperations::kMaxCorners );
	EXPECT_FALSE( ColliderOperations::AddCorner( piece, ColliderOperations::FindFarthestPoint( piece.hull, points ).point ) );
}

TEST( ColliderOperationsTests, MovedCornersArePinnedAndSurviveGenerating )
{
	const std::vector<Vec3> points = MakePotato();
	ColliderPiece           piece  = MakePiece( points );
	const Vec3              corner = piece.hull.GetCorners()[5];
	const Vec3              moved  = corner * Scalar( 1.3f );
	ASSERT_TRUE( ColliderOperations::MoveCorner( piece, corner, moved ) );
	ExpectConvex( piece.hull );
	EXPECT_FALSE( ColliderOperations::HasCorner( piece.hull, corner ) );
	ASSERT_TRUE( ColliderOperations::HasCorner( piece.hull, moved ) );
	ASSERT_TRUE( ColliderOperations::IsPinned( piece, moved ) );

	for( const float fit : { 0.0f, 0.5f, 1.0f } )
	{
		for( const u32 maxCorners : { 6u, 24u, 64u } )
		{
			piece.settings.fit        = fit;
			piece.settings.maxCorners = maxCorners;
			const ConvexHull hull     = ColliderOperations::Generate( points, piece.settings );
			ExpectConvex( hull );
			EXPECT_TRUE( ColliderOperations::HasCorner( hull, moved ) );
		}
	}

	// Note: Moving it again leaves a single pin, and moving it inside leaves none
	ASSERT_TRUE( ColliderOperations::MoveCorner( piece, moved, corner * Scalar( 1.2f ) ) );
	EXPECT_EQ( piece.settings.pinned.size(), 1u );
	ASSERT_TRUE( ColliderOperations::MoveCorner( piece, corner * Scalar( 1.2f ), Vec3::V_Zero ) );
	EXPECT_TRUE( piece.settings.pinned.empty() );
	ExpectConvex( piece.hull );
}

TEST( ColliderOperationsTests, DeletingStopsBeforeNothingIsLeft )
{
	ColliderPiece piece = MakePiece( MakePotato() );
	while( piece.hull.GetMesh().GetCornerCount() > 4 )
	{
		const Vec3 corner = piece.hull.GetCorners()[0];
		ASSERT_TRUE( ColliderOperations::DeleteCorner( piece, corner ) );
		EXPECT_FALSE( ColliderOperations::HasCorner( piece.hull, corner ) );
		ExpectConvex( piece.hull );
	}
	EXPECT_FALSE( ColliderOperations::DeleteCorner( piece, piece.hull.GetCorners()[0] ) );
	EXPECT_FALSE( ColliderOperations::DeleteCorner( piece, Vec3( 50.0f, 0.0f, 0.0f ) ) );
	EXPECT_EQ( piece.hull.GetMesh().GetCornerCount(), 4u );
}

TEST( ColliderOperationsTests, ACutLeavesAFlatEnd )
{
	const std::vector<Vec3> points = MakePotato();
	ColliderSettings        settings;
	const BoundingBox       before = ColliderOperations::Generate( points, settings ).GetBounds();
	settings.cuts                  = { ColliderCut{ 3, 0.1f }, ColliderCut{ 0, 0.2f } };
	const ConvexHull hull          = ColliderOperations::Generate( points, settings );
	ExpectConvex( hull );
	EXPECT_NEAR( hull.GetBounds().min.y, before.min.y + before.GetSize().y * 0.1f, 1e-3f );
	EXPECT_NEAR( hull.GetBounds().max.x, before.max.x - before.GetSize().x * 0.2f, 1e-3f );

	const auto hasFace = [&hull]( const Vec3& normal ) {
		return std::any_of( hull.GetPlanes().begin(), hull.GetPlanes().end(), [&normal]( const Plane& plane ) { return plane.normal.Dot( normal ) > 0.9999f; } );
	};
	EXPECT_TRUE( hasFace( -Vec3::V_Up ) );
	EXPECT_TRUE( hasFace( Vec3::V_Right ) );

	// Note: A plane that misses it changes nothing, and one with all of it in front leaves nothing
	EXPECT_EQ( ColliderOperations::Cut( hull, Plane( Vec3::V_Up, 50.0f ) ).GetCorners().size(), hull.GetCorners().size() );
	EXPECT_TRUE( ColliderOperations::Cut( hull, Plane( Vec3::V_Up, -50.0f ) ).IsEmpty() );
}

TEST( ColliderOperationsTests, MovingTheModelMovesWhatMakesIt )
{
	const std::vector<Vec3> points = MakePotato();
	ColliderPiece           piece;
	piece.settings.cuts = { ColliderCut{ 3, 0.1f } };
	piece.hull          = ColliderOperations::Generate( points, piece.settings );
	ASSERT_TRUE( ColliderOperations::MoveCorner( piece, piece.hull.GetCorners()[0], piece.hull.GetCorners()[0] * Scalar( 1.2f ) ) );
	const Vec3 pinned = piece.settings.pinned[0];

	// Note: Down turns to +X or -X
	const Matrix44 matrix = MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );
	const u32      side   = TransformDirection( matrix, -Vec3::V_Up ).x > 0.0f ? 0 : 1;
	ColliderOperations::Transform( piece, matrix );
	EXPECT_EQ( piece.settings.cuts[0].side, side );
	EXPECT_TRUE( piece.settings.pinned[0] == TransformPoint( matrix, pinned ) );
	EXPECT_TRUE( ColliderOperations::HasCorner( piece.hull, piece.settings.pinned[0] ) );
}

TEST( ColliderOperationsTests, ItIsMadeFromTheWholeModelOrSomeMeshes )
{
	ModelAsset asset;
	asset.AddMesh( "Left", PolygonPrimitives::MakeCube( 2.0f ) );
	asset.AddMesh( "Right", PolygonPrimitives::MakeCube( 2.0f ) );
	asset.skeleton.bones[asset.meshes[1].bone].defaultTransform.position = Vec3( 10.0f, 0.0f, 0.0f );

	const ConvexHull whole( ColliderOperations::GetModelPoints( asset, {} ) );
	const ConvexHull right( ColliderOperations::GetModelPoints( asset, { "Right" } ) );
	EXPECT_TRUE( IsClose( whole.GetBounds().GetSize(), Vec3( 12.0f, 2.0f, 2.0f ), 1e-4f ) );
	EXPECT_TRUE( IsClose( right.GetBounds().min, Vec3( 9.0f, -1.0f, -1.0f ), 1e-4f ) );
	EXPECT_TRUE( ColliderOperations::GetModelPoints( asset, { "Gone" } ).empty() );
	EXPECT_TRUE( ColliderOperations::Generate( {}, ColliderSettings() ).IsEmpty() );

	// Note: A cube keeps its six faces at any fit
	for( const float fit : { 0.0f, 0.5f, 1.0f } )
	{
		ColliderSettings settings;
		settings.fit          = fit;
		const ConvexHull cube = ColliderOperations::Generate( right.GetCorners(), settings );
		EXPECT_EQ( cube.GetMesh().GetFaceCount(), 6u );
		EXPECT_NEAR( cube.GetVolume(), 8.0f, 1e-3f );
	}
}

TEST( ColliderOperationsTests, TheLabsModelsWork )
{
	for( const std::string name : { "teapot", "suzanne", "bunny", "dragon" } )
	{
		SCOPED_TRACE( name );
		ModelAsset asset;
		ASSERT_TRUE( ObjFile::Import( LABS_ASSETS_PATH "models/" + name + ".obj", asset ) );
		const std::vector<Vec3> points = ColliderOperations::GetModelPoints( asset, {} );
		const ConvexHull        full( points );
		ASSERT_FALSE( full.IsEmpty() );
		const Vec3  size    = full.GetBounds().GetSize();
		const float largest = Max( Max( size.x, size.y ), size.z );

		ColliderSettings settings;
		settings.fit          = 0.0f;
		const ConvexHull hull = ColliderOperations::Generate( points, settings );
		ExpectConvex( hull );
		EXPECT_LT( ColliderOperations::FindFarthestPoint( hull, points ).distance, largest * 0.03f );

		settings.fit            = 1.0f;
		const ConvexHull around = ColliderOperations::Generate( points, settings );
		ExpectConvex( around );
		EXPECT_LT( ColliderOperations::FindFarthestPoint( around, points ).distance, largest * 0.001f );
		EXPECT_LT( around.GetVolume(), full.GetVolume() * 1.1f );

		// Note: The one kept beside it is for this model
		std::vector<ColliderPiece> kept;
		ASSERT_TRUE( ColliderAsset::ReadFile( LABS_ASSETS_PATH "colliders/" + name + ".collider", kept ) );
		ASSERT_EQ( kept.size(), 1u );
		ExpectConvex( kept[0].hull );
		EXPECT_LT( ColliderOperations::FindFarthestPoint( kept[0].hull, points ).distance, largest * 0.02f );
	}
}
