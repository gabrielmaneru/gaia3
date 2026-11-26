#include "modelSelection.h"

#include <gfx/polygonMesh.h>
#include <math/mathHelpers.h>
#include <math/matrix.h>
#include <math/quaternionTransforms.h>
#include <math/transform.h>
#include <math/vectorTransforms.h>

#include <gtest/gtest.h>

#include <initializer_list>
#include <string>
#include <vector>

namespace
{
void AddPolygon( PolygonMesh& mesh, std::initializer_list<u32> positions, u32 meshIndex, const std::string& slot )
{
	Polygon polygon;
	polygon.firstCorner  = static_cast<u32>( mesh.corners.size() );
	polygon.cornerCount  = static_cast<u32>( positions.size() );
	polygon.mesh         = meshIndex;
	polygon.materialSlot = slot;
	for( const u32 position : positions )
	{
		mesh.corners.push_back( PolygonCorner{ position } );
	}
	mesh.polygons.push_back( polygon );
}

// Note: A quad one unit across around the origin, facing the camera, and a triangle beside it in another material
PolygonMesh MakeQuadAndTriangle()
{
	PolygonMesh mesh;
	mesh.positions = { Vec3( -0.5f, -0.5f, 0.0f ), Vec3( 0.5f, -0.5f, 0.0f ), Vec3( 0.5f, 0.5f, 0.0f ), Vec3( -0.5f, 0.5f, 0.0f ), Vec3( 0.9f, 0.9f, 0.0f ) };
	mesh.meshNames = { "panel" };
	AddPolygon( mesh, { 0, 1, 2, 3 }, 0, "wood" );
	AddPolygon( mesh, { 1, 4, 2 }, 0, "metal" );
	return mesh;
}

// Note: With no camera at all, clip space is the model's space, so the quad lands on a 100 by 100 image with its
// corners at 25 and 75 pixels, y down
ScreenProjection MakeFlatProjection()
{
	ScreenProjection projection;
	projection.size = rect{ 100, 100 };
	return projection;
}
} // namespace

TEST( ModelSelectionTests, PointsLandOnThePixelsTheyCover )
{
	const ScreenProjection projection = MakeFlatProjection();

	Vec2 pixel;
	ASSERT_TRUE( projection.Project( Vec3( -0.5f, 0.5f, 0.0f ), pixel ) );
	EXPECT_TRUE( pixel == Vec2( 25.0f, 25.0f ) );
	ASSERT_TRUE( projection.Project( Vec3( 0.5f, -0.5f, 0.0f ), pixel ) );
	EXPECT_TRUE( pixel == Vec2( 75.0f, 75.0f ) );
}

TEST( ModelSelectionTests, PointsBehindTheCameraHaveNoPixel )
{
	ScreenProjection projection = MakeFlatProjection();
	projection.modelViewProjection.col[3].w = -1.0f;

	Vec2 pixel;
	EXPECT_FALSE( projection.Project( Vec3( 0.0f, 0.0f, 0.0f ), pixel ) );
}

TEST( ModelSelectionTests, AFaceKnowsItsSubMesh )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	EXPECT_EQ( ModelSelection::GetSubMeshIndex( mesh, 0 ), 0u );
	EXPECT_EQ( ModelSelection::GetSubMeshIndex( mesh, 1 ), 1u );
}

TEST( ModelSelectionTests, AClickNearACornerPicksItsVertex )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	// Note: Near the bottom right corner, which is position 1
	EXPECT_EQ( ModelSelection::FindNearestVertex( mesh, 0, MakeFlatProjection(), Vec2( 70.0f, 70.0f ) ), 1u );
	EXPECT_EQ( ModelSelection::FindNearestVertex( mesh, 0, MakeFlatProjection(), Vec2( 30.0f, 28.0f ) ), 3u );
}

TEST( ModelSelectionTests, AClickNearASidePicksItsEdge )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	PolygonEdge edge;
	ASSERT_TRUE( ModelSelection::FindNearestEdge( mesh, 0, MakeFlatProjection(), Vec2( 50.0f, 73.0f ), edge ) );
	EXPECT_EQ( edge, ( PolygonEdge{ 0, 1 } ) );

	// Note: Lower index first, even though the quad runs from 3 back to 0
	ASSERT_TRUE( ModelSelection::FindNearestEdge( mesh, 0, MakeFlatProjection(), Vec2( 27.0f, 50.0f ), edge ) );
	EXPECT_EQ( edge, ( PolygonEdge{ 0, 3 } ) );
}

TEST( ModelSelectionTests, ADiagonalIsNeverAnEdge )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	// Note: The middle of the quad sits on the diagonal its triangles share, the nearest real side is picked instead
	PolygonEdge edge;
	ASSERT_TRUE( ModelSelection::FindNearestEdge( mesh, 0, MakeFlatProjection(), Vec2( 52.0f, 49.0f ), edge ) );
	EXPECT_FALSE( edge == ( PolygonEdge{ 0, 2 } ) );
	EXPECT_FALSE( edge == ( PolygonEdge{ 1, 3 } ) );
}

TEST( ModelSelectionTests, VerticesCountTheFacesTheyAreIn )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	EXPECT_EQ( ModelSelection::CountFacesAtVertex( mesh, 1 ), 2u );
	EXPECT_EQ( ModelSelection::CountFacesAtVertex( mesh, 0 ), 1u );
	EXPECT_EQ( ModelSelection::CountFacesAtVertex( mesh, 4 ), 1u );
}

TEST( ModelSelectionTests, AFaceCoversItsCornersOnce )
{
	PolygonMesh mesh = MakeQuadAndTriangle();
	AddPolygon( mesh, { 0, 1, 1, 2 }, 0, "wood" );

	EXPECT_EQ( ModelSelection::GetPolygonPositions( mesh, 0 ), ( std::vector<u32>{ 0, 1, 2, 3 } ) );
	EXPECT_EQ( ModelSelection::GetPolygonPositions( mesh, 2 ), ( std::vector<u32>{ 0, 1, 2 } ) );
}

TEST( ModelSelectionTests, AMeshOrSubMeshCoversItsFacesPositions )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	EXPECT_EQ( ModelSelection::GetMeshPositions( mesh, 0, -1 ), ( std::vector<u32>{ 0, 1, 2, 3, 4 } ) );
	EXPECT_EQ( ModelSelection::GetMeshPositions( mesh, 0, 1 ), ( std::vector<u32>{ 1, 4, 2 } ) );
	EXPECT_TRUE( ModelSelection::GetMeshPositions( mesh, 0, 5 ).empty() );
}

TEST( ModelSelectionTests, AMeshOrSubMeshListsItsFaces )
{
	PolygonMesh mesh = MakeQuadAndTriangle();
	mesh.meshNames.push_back( "other" );
	AddPolygon( mesh, { 0, 1, 2 }, 1, "stone" );

	EXPECT_EQ( ModelSelection::GetMeshPolygons( mesh, 0, -1 ), ( std::vector<u32>{ 0, 1 } ) );
	EXPECT_EQ( ModelSelection::GetMeshPolygons( mesh, 0, 1 ), ( std::vector<u32>{ 1 } ) );
	EXPECT_EQ( ModelSelection::GetMeshPolygons( mesh, 1, -1 ), ( std::vector<u32>{ 2 } ) );
	EXPECT_TRUE( ModelSelection::GetMeshPolygons( mesh, 0, 5 ).empty() );
}

TEST( ModelSelectionTests, MovingAPositionTouchesTheFacesAroundIt )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	// Note: Vertex 1 is shared by both faces, vertex 0 only by the quad
	EXPECT_EQ( ModelSelection::GetPolygonsAtPositions( mesh, { 1 } ), ( std::vector<u32>{ 0, 1 } ) );
	EXPECT_EQ( ModelSelection::GetPolygonsAtPositions( mesh, { 0 } ), ( std::vector<u32>{ 0 } ) );
}

TEST( ModelSelectionTests, TheGizmoSitsAtTheSelectionsCentre )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	EXPECT_TRUE( IsClose( ModelSelection::GetCentre( mesh, { 0, 1, 2, 3 } ), Vec3::V_Zero, 1e-6f ) );
	EXPECT_TRUE( ModelSelection::GetCentre( mesh, {} ) == Vec3::V_Zero );
}

TEST( ModelSelectionTests, ADragMovesTheModelsPositionsByTheSameAmount )
{
	const Matrix44 start   = Transform( Vec3( 1.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ).ToMatrix44();
	const Matrix44 current = Transform( Vec3( 1.0f, 2.0f, 0.0f ), Quat(), Vec3::V_One ).ToMatrix44();

	const Matrix44 move = ModelSelection::GetLocalMove( start, current, Matrix44() );
	EXPECT_TRUE( IsClose( Vec3( move * Vec4( Vec3( 1.0f, 0.0f, 0.0f ), 1.0f ) ), Vec3( 1.0f, 2.0f, 0.0f ), 1e-5f ) );
}

TEST( ModelSelectionTests, ADragFollowsThePendingTransform )
{
	// Note: Shown twice as big, a drag of 2 in the world is 1 in the model's own space
	const Matrix44 pending = Transform( Vec3( 5.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ).ToMatrix44();
	const Matrix44 start   = Transform( Vec3( 5.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ).ToMatrix44();
	const Matrix44 current = Transform( Vec3( 5.0f, 2.0f, 0.0f ), Quat(), Vec3::V_One ).ToMatrix44();

	const Matrix44 move  = ModelSelection::GetLocalMove( start, current, pending );
	const Vec3     moved = Vec3( move * Vec4( Vec3::V_Zero, 1.0f ) );
	EXPECT_TRUE( IsClose( moved, Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );

	// Note: Where it is drawn, through the pending transform, is where the gizmo went
	EXPECT_TRUE( IsClose( Vec3( pending * Vec4( moved, 1.0f ) ), Vec3( 5.0f, 2.0f, 0.0f ), 1e-5f ) );
}

TEST( ModelSelectionTests, ADragRotatesAroundTheGizmo )
{
	// Note: A quarter turn around Y about the gizmo at 1, 0, 0 takes 2, 0, 0 to 1, 0, -1
	const Matrix44 start   = Transform( Vec3( 1.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ).ToMatrix44();
	const Matrix44 current = Transform( Vec3( 1.0f, 0.0f, 0.0f ), QuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ), Vec3::V_One ).ToMatrix44();

	const Matrix44 move = ModelSelection::GetLocalMove( start, current, Matrix44() );
	EXPECT_TRUE( IsClose( Vec3( move * Vec4( Vec3( 2.0f, 0.0f, 0.0f ), 1.0f ) ), Vec3( 1.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Vec3( move * Vec4( Vec3( 1.0f, 0.0f, 0.0f ), 1.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( ModelSelectionTests, EveryModeHasAName )
{
	EXPECT_STREQ( ModelSelection::GetModeName( SelectionMode::Vertex ), "Vertex" );
	EXPECT_STREQ( ModelSelection::GetModeName( SelectionMode::SubMesh ), "Sub-mesh" );
	EXPECT_STREQ( ModelSelection::GetModeName( static_cast<SelectionMode>( kSelectionModeCount - 1 ) ), "Mesh" );
}
