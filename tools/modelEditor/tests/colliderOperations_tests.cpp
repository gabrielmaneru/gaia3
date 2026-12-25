#include "colliderOperations.h"
#include "polygonPrimitives.h"
#include "testAsserts.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/objFile.h>
#include <core/physics/colliderAsset.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <string>
#include <vector>

namespace
{
// Note: A lumpy shape, with many more corners than a collider can have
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

ColliderShape MakeShape( const std::vector<Vec3>& points )
{
	ColliderShape shape;
	shape.Editor_settings.maxCorners = 20;
	shape.hull                       = ColliderOperations::Generate( points, shape.Editor_settings );
	return shape;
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
	ColliderShape           shape  = MakeShape( points );
	const float             before = ColliderOperations::FindFarthestPoint( shape.hull, points ).distance;
	for( u32 i = 0; i < 20; ++i )
	{
		const Vec3 point = ColliderOperations::FindFarthestPoint( shape.hull, points ).point;
		ASSERT_TRUE( ColliderOperations::AddCorner( shape, point ) );
		EXPECT_TRUE( ColliderOperations::HasCorner( shape.hull, point ) );
		EXPECT_TRUE( ColliderOperations::IsPinned( shape, point ) );
		ExpectConvex( shape.hull );
	}
	EXPECT_LT( ColliderOperations::FindFarthestPoint( shape.hull, points ).distance, before );

	// Note: A point inside, and one where there is already a corner
	const ConvexHull full = shape.hull;
	EXPECT_FALSE( ColliderOperations::AddCorner( shape, Vec3::V_Zero ) );
	EXPECT_FALSE( ColliderOperations::AddCorner( shape, shape.hull.GetCorners()[0] ) );
	EXPECT_TRUE( shape.hull.GetCorners() == full.GetCorners() );
}

TEST( ColliderOperationsTests, ThereIsALimitOfCorners )
{
	const std::vector<Vec3> points = MakePotato();
	ColliderShape           shape;
	shape.Editor_settings.maxCorners = 1000;
	shape.Editor_settings.fit        = 0.0f;
	shape.hull                       = ColliderOperations::Generate( points, shape.Editor_settings );
	ASSERT_EQ( shape.hull.GetMesh().GetCornerCount(), ColliderOperations::kMaxCorners );
	EXPECT_FALSE( ColliderOperations::AddCorner( shape, ColliderOperations::FindFarthestPoint( shape.hull, points ).point ) );
}

TEST( ColliderOperationsTests, MovedCornersArePinnedAndSurviveGenerating )
{
	const std::vector<Vec3> points = MakePotato();
	ColliderShape           shape  = MakeShape( points );
	const Vec3              corner = shape.hull.GetCorners()[5];
	const Vec3              moved  = corner * Scalar( 1.3f );
	ASSERT_TRUE( ColliderOperations::MoveCorner( shape, corner, moved ) );
	ExpectConvex( shape.hull );
	EXPECT_FALSE( ColliderOperations::HasCorner( shape.hull, corner ) );
	ASSERT_TRUE( ColliderOperations::HasCorner( shape.hull, moved ) );
	ASSERT_TRUE( ColliderOperations::IsPinned( shape, moved ) );

	for( const float fit : { 0.0f, 0.5f, 1.0f } )
	{
		for( const u32 maxCorners : { 6u, 24u, 64u } )
		{
			shape.Editor_settings.fit        = fit;
			shape.Editor_settings.maxCorners = maxCorners;
			const ConvexHull hull            = ColliderOperations::Generate( points, shape.Editor_settings );
			ExpectConvex( hull );
			EXPECT_TRUE( ColliderOperations::HasCorner( hull, moved ) );
		}
	}

	// Note: Moving the corner again leaves only one pin, and moving it inside leaves none
	ASSERT_TRUE( ColliderOperations::MoveCorner( shape, moved, corner * Scalar( 1.2f ) ) );
	EXPECT_EQ( shape.Editor_settings.pinned.size(), 1u );
	ASSERT_TRUE( ColliderOperations::MoveCorner( shape, corner * Scalar( 1.2f ), Vec3::V_Zero ) );
	EXPECT_TRUE( shape.Editor_settings.pinned.empty() );
	ExpectConvex( shape.hull );
}

TEST( ColliderOperationsTests, DeletingStopsBeforeNothingIsLeft )
{
	ColliderShape shape = MakeShape( MakePotato() );
	while( shape.hull.GetMesh().GetCornerCount() > 4 )
	{
		const Vec3 corner = shape.hull.GetCorners()[0];
		ASSERT_TRUE( ColliderOperations::DeleteCorner( shape, corner ) );
		EXPECT_FALSE( ColliderOperations::HasCorner( shape.hull, corner ) );
		ExpectConvex( shape.hull );
	}
	EXPECT_FALSE( ColliderOperations::DeleteCorner( shape, shape.hull.GetCorners()[0] ) );
	EXPECT_FALSE( ColliderOperations::DeleteCorner( shape, Vec3( 50.0f, 0.0f, 0.0f ) ) );
	EXPECT_EQ( shape.hull.GetMesh().GetCornerCount(), 4u );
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

	// Note: A plane with the whole hull behind it changes nothing, and one with the whole hull in front leaves nothing
	EXPECT_EQ( ColliderOperations::Cut( hull, Plane( Vec3::V_Up, 50.0f ) ).GetCorners().size(), hull.GetCorners().size() );
	EXPECT_TRUE( ColliderOperations::Cut( hull, Plane( Vec3::V_Up, -50.0f ) ).IsEmpty() );
}

TEST( ColliderOperationsTests, MovingTheModelMovesWhatMakesIt )
{
	const std::vector<Vec3> points = MakePotato();
	ColliderShape           shape;
	shape.Editor_settings.cuts   = { ColliderCut{ 3, 0.1f } };
	shape.Editor_settings.planes = { Plane( Vec3::V_Up, 1.0f ) };
	shape.hull                   = ColliderOperations::Generate( points, shape.Editor_settings );
	ASSERT_TRUE( ColliderOperations::MoveCorner( shape, shape.hull.GetCorners()[0], shape.hull.GetCorners()[0] * Scalar( 1.2f ) ) );
	const Vec3 pinned = shape.Editor_settings.pinned[0];

	// Note: This matrix turns the down side to +X or -X
	const Matrix44 matrix = MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ) * MakeRotation( GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );
	const u32      side   = TransformDirection( matrix, -Vec3::V_Up ).x > 0.0f ? 0 : 1;
	ColliderOperations::Transform( shape, matrix );
	EXPECT_EQ( shape.Editor_settings.cuts[0].side, side );
	EXPECT_NEAR( shape.Editor_settings.planes[0].GetSignedDistance( TransformPoint( matrix, Vec3( 7.0f, 1.0f, 2.0f ) ) ), 0.0f, 1e-4f );
	EXPECT_LT( shape.Editor_settings.planes[0].GetSignedDistance( TransformPoint( matrix, Vec3::V_Zero ) ), 0.0f );
	EXPECT_TRUE( shape.Editor_settings.pinned[0] == TransformPoint( matrix, pinned ) );
	EXPECT_TRUE( ColliderOperations::HasCorner( shape.hull, shape.Editor_settings.pinned[0] ) );
}

TEST( ColliderOperationsTests, ItIsMadeFromTheWholeModelOrSomeMeshes )
{
	ModelSource source;
	source.AddMesh( "Left", PolygonPrimitives::MakeCube( 2.0f ) );
	source.AddMesh( "Right", PolygonPrimitives::MakeCube( 2.0f ) );
	source.skeleton.bones[source.meshes[1].bone].defaultTransform.position = Vec3( 10.0f, 0.0f, 0.0f );

	const ConvexHull whole( ColliderOperations::GetModelPoints( source, {} ) );
	const ConvexHull right( ColliderOperations::GetModelPoints( source, { "Right" } ) );
	EXPECT_TRUE( IsClose( whole.GetBounds().GetSize(), Vec3( 12.0f, 2.0f, 2.0f ), 1e-4f ) );
	EXPECT_TRUE( IsClose( right.GetBounds().min, Vec3( 9.0f, -1.0f, -1.0f ), 1e-4f ) );
	EXPECT_TRUE( ColliderOperations::GetModelPoints( source, { "Gone" } ).empty() );
	EXPECT_TRUE( ColliderOperations::Generate( {}, ColliderSettings() ).IsEmpty() );

	// Note: A cube keeps its six faces with any fit
	for( const float fit : { 0.0f, 0.5f, 1.0f } )
	{
		ColliderSettings settings;
		settings.fit          = fit;
		const ConvexHull cube = ColliderOperations::Generate( right.GetCorners(), settings );
		EXPECT_EQ( cube.GetMesh().GetFaceCount(), 6u );
		EXPECT_NEAR( cube.GetVolume(), 8.0f, 1e-3f );
	}
}

TEST( ColliderOperationsTests, CuttingInTwoKeepsTheModelBetweenBothHalves )
{
	// Note: An L made of two boxes. Its hull has a large part that isn't in the model
	ModelSource source;
	source.AddMesh( "Foot", PolygonPrimitives::MakeCube( 2.0f ) );
	source.AddMesh( "Leg", PolygonPrimitives::MakeCube( 2.0f ) );
	source.skeleton.bones[source.meshes[0].bone].defaultTransform = ScaledTransform( Vec3::V_Zero, Quat::V_Identity, Vec3( 4.0f, 1.0f, 1.0f ) );
	source.skeleton.bones[source.meshes[1].bone].defaultTransform = ScaledTransform( Vec3( -3.0f, 4.0f, 0.0f ), Quat::V_Identity, Vec3( 1.0f, 3.0f, 1.0f ) );

	ColliderShape shape;
	shape.Editor_settings.cuts = { ColliderCut{ 3, 0.0f }, ColliderCut{ 0, 0.0f } };
	shape.density              = 2.0f;
	shape.hull                 = ColliderOperations::Generate( ColliderOperations::GetModelPoints( source, {} ), shape.Editor_settings );
	EXPECT_GT( shape.hull.GetVolume(), 50.0f );

	const Plane   plane( Vec3::V_Up, 1.0f );
	ColliderShape behind;
	ColliderShape front;
	ASSERT_TRUE( ColliderOperations::CutInTwo( shape, source, plane, behind, front ) );
	EXPECT_NEAR( behind.hull.GetVolume(), 32.0f, 1e-2f );
	EXPECT_NEAR( front.hull.GetVolume(), 24.0f, 1e-2f );
	EXPECT_EQ( front.density, 2.0f );

	// Note: Only the lower half has the flat bottom, and both have the flat side
	EXPECT_EQ( behind.Editor_settings.cuts.size(), 2u );
	ASSERT_EQ( front.Editor_settings.cuts.size(), 1u );
	EXPECT_EQ( front.Editor_settings.cuts[0].side, 0u );

	// Note: One of the sides is empty
	EXPECT_FALSE( ColliderOperations::CutInTwo( shape, source, Plane( Vec3::V_Up, 50.0f ), behind, front ) );
}

TEST( ColliderOperationsTests, CuttingInsideTheModelLeavesNoHole )
{
	// Note: The corner where the three cuts meet isn't on any face of the cube
	ModelSource source;
	source.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ) );
	const Vec3 axes[3] = { Vec3::V_Right, Vec3::V_Up, Cross( Vec3::V_Right, Vec3::V_Up ) };
	for( u32 octant = 0; octant < 8; ++octant )
	{
		std::vector<Plane> planes;
		Vec3               size;
		for( u32 axis = 0; axis < 3; ++axis )
		{
			const bool bFront = ( octant >> axis ) % 2 == 1;
			const Vec3 normal = axes[axis];
			planes.push_back( bFront ? Plane( -normal, -0.25f ) : Plane( normal, 0.25f ) );
			size[axis] = bFront ? 0.75f : 1.25f;
		}

		const ConvexHull hull( ColliderOperations::GetModelPoints( source, {}, planes ) );
		EXPECT_EQ( hull.GetMesh().GetCornerCount(), 8u );
		EXPECT_NEAR( hull.GetVolume(), size.x * size.y * size.z, 1e-3f );
	}

	// Note: Planes that meet outside of the model don't add anything
	const ConvexHull whole( ColliderOperations::GetModelPoints( source, {}, { Plane( Vec3::V_Right, 5.0f ), Plane( Vec3::V_Up, 5.0f ), Plane( Cross( Vec3::V_Right, Vec3::V_Up ), 5.0f ) } ) );
	EXPECT_NEAR( whole.GetVolume(), 8.0f, 1e-3f );
}

TEST( ColliderOperationsTests, AShapeStaysOnItsSideWhenItIsMadeAgain )
{
	ModelSource source;
	ASSERT_TRUE( ObjFile::Import( LABS_ASSETS_PATH "props/teapot/teapot.obj", source ) );
	ColliderShape shape;
	shape.hull = ColliderOperations::Generate( ColliderOperations::GetModelPoints( source, {} ), shape.Editor_settings );

	std::mt19937                          generator( 3 );
	std::uniform_real_distribution<float> random( -1.0f, 1.0f );
	for( u32 i = 0; i < 12; ++i )
	{
		const float   x      = random( generator );
		const float   y      = random( generator );
		const Vec3    normal = NormalizeSafe( Vec3( x, y, random( generator ) ) );
		const Plane   plane  = Plane::FromPointAndNormal( shape.hull.GetBounds().GetCenter() + normal * Scalar( 0.3f * random( generator ) ), normal );
		ColliderShape halves[2];
		ASSERT_TRUE( ColliderOperations::CutInTwo( shape, source, plane, halves[0], halves[1] ) );

		float volume = 0.0f;
		for( ColliderShape& half : halves )
		{
			const std::vector<Vec3> points = ColliderOperations::GetModelPoints( source, {}, half.Editor_settings.planes );
			for( const float fit : { 0.0f, 0.5f, 1.0f } )
			{
				half.Editor_settings.fit = fit;
				half.hull                = ColliderOperations::Generate( points, half.Editor_settings );
				ExpectConvex( half.hull );
				for( const Vec3& corner : half.hull.GetCorners() )
				{
					EXPECT_LE( half.Editor_settings.planes[0].GetSignedDistance( corner ), 1e-3f );
				}
			}
			EXPECT_LT( ColliderOperations::FindFarthestPoint( half.hull, points ).distance, 0.01f );
			volume += ConvexHull( points ).GetVolume();
		}
		EXPECT_LT( volume, ConvexHull( ColliderOperations::GetModelPoints( source, {} ) ).GetVolume() * 1.001f );

		// Note: A second cut keeps the plane of the first one
		ColliderShape quarters[2];
		const Plane   second = Plane::FromPointAndNormal( halves[0].hull.GetBounds().GetCenter(), NormalizeSafe( Cross( normal, Vec3( 0.3f, 0.5f, 0.8f ) ) ) );
		ASSERT_TRUE( ColliderOperations::CutInTwo( halves[0], source, second, quarters[0], quarters[1] ) );
		EXPECT_EQ( quarters[1].Editor_settings.planes.size(), 2u );
		for( const Vec3& corner : quarters[1].hull.GetCorners() )
		{
			EXPECT_LE( plane.GetSignedDistance( corner ), 1e-3f );
			EXPECT_GE( second.GetSignedDistance( corner ), -1e-3f );
		}
	}
}

TEST( ColliderOperationsTests, WhatIsInAnotherShapeDoesNotStickOut )
{
	ColliderData data;
	data.bodies.resize( 2 );
	ColliderShape& first  = data.bodies[0].shapes.emplace_back();
	ColliderShape& second = data.bodies[1].shapes.emplace_back();
	ModelSource    source;
	source.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ) );
	const std::vector<Vec3> cube = ColliderOperations::GetModelPoints( source, {} );
	first.hull                   = ConvexHull( cube );
	second.hull                  = first.hull.Transformed( MakeTranslation( Vec3( 5.0f, 0.0f, 0.0f ) ) );

	const std::vector<Vec3> points = { Vec3( 0.5f, 0.0f, 0.0f ), Vec3( 5.5f, 0.0f, 0.0f ), Vec3( 1.5f, 0.0f, 0.0f ) };
	EXPECT_NEAR( ColliderOperations::FindFarthestPoint( first.hull, points ).distance, 4.5f, 1e-4f );
	EXPECT_NEAR( ColliderOperations::FindFarthestPoint( data, points ).distance, 0.5f, 1e-4f );
	EXPECT_TRUE( ColliderOperations::FindFarthestPoint( data, points ).point == points[2] );
	EXPECT_EQ( ColliderOperations::FindFarthestPoint( ColliderData(), points ).distance, 0.0f );

	// Note: Does the same with each solid that isn't a hull
	for( const ColliderType type : { ColliderType::Box, ColliderType::Cylinder, ColliderType::Capsule, ColliderType::Sphere } )
	{
		ASSERT_TRUE( ColliderOperations::SetType( first, type, source ) );
		EXPECT_NEAR( ColliderOperations::FindFarthestPoint( data, points ).distance, 0.5f, 1e-4f );
		ASSERT_TRUE( ColliderOperations::SetType( first, ColliderType::Hull, source ) );
	}
}

TEST( ColliderOperationsTests, TheLabsModelsWork )
{
	for( const std::string name : { "teapot", "suzanne", "bunny", "dragon" } )
	{
		SCOPED_TRACE( name );
		ModelSource source;
		ASSERT_TRUE( ObjFile::Import( LABS_ASSETS_PATH "props/" + name + "/" + name + ".obj", source ) );
		const std::vector<Vec3> points = ColliderOperations::GetModelPoints( source, {} );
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

		// Note: The .collider next to the model is the one that it uses
		ColliderData keptData;
		ASSERT_TRUE( ColliderAsset::ReadFile( LABS_ASSETS_PATH "props/" + name + "/" + name + "_hull.collider", keptData ) );
		const std::vector<ColliderShape>& kept = keptData.bodies[0].shapes;
		ASSERT_EQ( kept.size(), 1u );
		ExpectConvex( kept[0].hull );
		EXPECT_LT( ColliderOperations::FindFarthestPoint( kept[0].hull, points ).distance, largest * 0.02f );
		if( name == "dragon" )
			continue;

		ColliderData data;
		ASSERT_TRUE( ColliderAsset::ReadFile( LABS_ASSETS_PATH "props/" + name + "/" + name + "_comp.collider", data ) );
		const std::vector<ColliderShape>& shapes = data.bodies[0].shapes;
		EXPECT_GT( shapes.size(), 1u );
		float volume = 0.0f;
		for( const ColliderShape& shape : shapes )
		{
			ExpectConvex( shape.hull );
			volume += shape.hull.GetVolume();
			for( const Plane& plane : shape.Editor_settings.planes )
			{
				for( const Vec3& corner : shape.hull.GetCorners() )
				{
					EXPECT_LT( plane.GetSignedDistance( corner ), largest * 1e-3f );
				}
			}
		}
		EXPECT_LT( volume, kept[0].hull.GetVolume() * 0.9f );
		EXPECT_LT( ColliderOperations::FindFarthestPoint( data, points ).distance, largest * 0.02f );
	}
}
