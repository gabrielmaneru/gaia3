#include "modelSelection.h"
#include "testAsserts.h"

#include <core/model/polygonMesh.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrix.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/topology/box.h>
#include <core/math/scaledTransform.h>
#include <core/math/vectorTransforms.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <initializer_list>
#include <string>
#include <vector>

namespace
{
void AddPolygon( PolygonMesh& mesh, std::initializer_list<u32> positions, const std::string& slot )
{
	Polygon polygon;
	polygon.firstVertex  = static_cast<u32>( mesh.vertices.size() );
	polygon.vertexCount  = static_cast<u32>( positions.size() );
	polygon.materialSlot = slot;
	for( const u32 position : positions )
	{
		mesh.vertices.push_back( PolygonVertex{ position } );
	}
	mesh.polygons.push_back( polygon );
}

PolygonMesh MakeQuadAndTriangle()
{
	PolygonMesh mesh;
	mesh.positions = { Vec3( -0.5f, -0.5f, 0.0f ), Vec3( 0.5f, -0.5f, 0.0f ), Vec3( 0.5f, 0.5f, 0.0f ), Vec3( -0.5f, 0.5f, 0.0f ), Vec3( 0.9f, 0.9f, 0.0f ) };
	AddPolygon( mesh, { 0, 1, 2, 3 }, "wood" );
	AddPolygon( mesh, { 1, 4, 2 }, "metal" );
	return mesh;
}

// Note: Without a camera, the space of the model is the clip space, and the vertices of the quad are at 25 and 75 pixels
ScreenProjection MakeFlatProjection()
{
	ScreenProjection projection;
	projection.size = rect{ 100, 100 };
	return projection;
}
} // namespace

TEST( ModelSelectionTests, AFaceKnowsItsSubMesh )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	EXPECT_EQ( ModelSelection::GetSubMeshIndex( mesh, 0 ), 0u );
	EXPECT_EQ( ModelSelection::GetSubMeshIndex( mesh, 1 ), 1u );
}

TEST( ModelSelectionTests, AClickNearAVertexPicksItsVertex )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	EXPECT_EQ( ModelSelection::FindNearestVertex( mesh, 0, MakeFlatProjection(), Vec2( 70.0f, 70.0f ) ), 1u );
	EXPECT_EQ( ModelSelection::FindNearestVertex( mesh, 0, MakeFlatProjection(), Vec2( 30.0f, 28.0f ) ), 3u );
}

TEST( ModelSelectionTests, AClickNearASidePicksItsEdge )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	PolygonEdge edge;
	ASSERT_TRUE( ModelSelection::FindNearestEdge( mesh, 0, MakeFlatProjection(), Vec2( 50.0f, 73.0f ), edge ) );
	EXPECT_EQ( edge, ( PolygonEdge{ 0, 1 } ) );

	// Note: The lower index goes first, even though the quad goes from 3 back to 0
	ASSERT_TRUE( ModelSelection::FindNearestEdge( mesh, 0, MakeFlatProjection(), Vec2( 27.0f, 50.0f ), edge ) );
	EXPECT_EQ( edge, ( PolygonEdge{ 0, 3 } ) );
}

TEST( ModelSelectionTests, ADiagonalIsNeverAnEdge )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	// Note: The middle of the quad is on the diagonal between its triangles, but it picks the nearest side of the quad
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

TEST( ModelSelectionTests, AFaceCoversItsVerticesOnce )
{
	PolygonMesh mesh = MakeQuadAndTriangle();
	AddPolygon( mesh, { 0, 1, 1, 2 }, "wood" );

	EXPECT_EQ( ModelSelection::GetPolygonPositions( mesh, 0 ), ( std::vector<u32>{ 0, 1, 2, 3 } ) );
	EXPECT_EQ( ModelSelection::GetPolygonPositions( mesh, 2 ), ( std::vector<u32>{ 0, 1, 2 } ) );
}

TEST( ModelSelectionTests, AMeshOrSubMeshCoversItsFacesPositions )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	EXPECT_EQ( ModelSelection::GetMeshPositions( mesh, -1 ), ( std::vector<u32>{ 0, 1, 2, 3, 4 } ) );
	EXPECT_EQ( ModelSelection::GetMeshPositions( mesh, 1 ), ( std::vector<u32>{ 1, 4, 2 } ) );
	EXPECT_TRUE( ModelSelection::GetMeshPositions( mesh, 5 ).empty() );
}

TEST( ModelSelectionTests, AGeometryOrSubMeshListsItsFaces )
{
	PolygonMesh mesh = MakeQuadAndTriangle();
	AddPolygon( mesh, { 0, 1, 2 }, "wood" );

	EXPECT_EQ( ModelSelection::GetMeshPolygons( mesh, -1 ), ( std::vector<u32>{ 0, 1, 2 } ) );
	EXPECT_EQ( ModelSelection::GetMeshPolygons( mesh, 0 ), ( std::vector<u32>{ 0, 2 } ) );
	EXPECT_EQ( ModelSelection::GetMeshPolygons( mesh, 1 ), ( std::vector<u32>{ 1 } ) );
	EXPECT_TRUE( ModelSelection::GetMeshPolygons( mesh, 5 ).empty() );
}

TEST( ModelSelectionTests, MovingAPositionTouchesTheFacesAroundIt )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	EXPECT_EQ( ModelSelection::GetPolygonsAtPositions( mesh, { 1 } ), ( std::vector<u32>{ 0, 1 } ) );
	EXPECT_EQ( ModelSelection::GetPolygonsAtPositions( mesh, { 0 } ), ( std::vector<u32>{ 0 } ) );
}

TEST( ModelSelectionTests, TheGizmoSitsAtTheSelectionsCenter )
{
	const PolygonMesh mesh = MakeQuadAndTriangle();

	EXPECT_TRUE( IsClose( ModelSelection::GetCenter( mesh, { 0, 1, 2, 3 } ), Vec3::V_Zero, 1e-6f ) );
	EXPECT_TRUE( ModelSelection::GetCenter( mesh, {} ) == Vec3::V_Zero );
}

TEST( ModelSelectionTests, EveryModeHasAName )
{
	EXPECT_STREQ( ModelSelection::GetModeName( SelectionMode::Vertex ), "Vertex" );
	EXPECT_STREQ( ModelSelection::GetModeName( SelectionMode::SubMesh ), "Sub-mesh" );
	EXPECT_STREQ( ModelSelection::GetModeName( static_cast<SelectionMode>( kSelectionModeCount - 1 ) ), "Sub-mesh" );
}

namespace
{
// Note: Is two units wide, and its front face looks to +Z
PolygonMesh MakeCube()
{
	PolygonMesh mesh;
	mesh.positions.resize( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( Vec3( -1.0f, -1.0f, -1.0f ), Vec3( 1.0f, 1.0f, 1.0f ), mesh.positions.data() );
	for( const auto& quad : BoxTopology::kQuads )
	{
		AddPolygon( mesh, { quad[0], quad[1], quad[2], quad[3] }, "" );
	}
	return mesh;
}

std::vector<u32> GetTriangleIndices( const PolygonMesh& mesh )
{
	std::vector<u32> indices;
	for( const Polygon& polygon : mesh.polygons )
	{
		for( u32 i = 1; i + 1 < polygon.vertexCount; ++i )
		{
			indices.insert( indices.end(), { mesh.vertices[polygon.firstVertex].position, mesh.vertices[polygon.firstVertex + i].position, mesh.vertices[polygon.firstVertex + i + 1].position } );
		}
	}
	return indices;
}

// Note: The camera is 6 units away, above and to the right. It sees three faces and doesn't see one corner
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

TEST( ModelSelectionTests, ARectangleSelectsWhatIsSeenOrEverythingThrough )
{
	const PolygonMesh      cube    = MakeCube();
	const std::vector<u32> indices = GetTriangleIndices( cube );
	BoundingBox2D          screen;
	screen.Add( Vec2( 0.0f, 0.0f ) );
	screen.Add( Vec2( 100.0f, 100.0f ) );
	for( const bool bOrthographic : { true, false } )
	{
		SCOPED_TRACE( bOrthographic ? "orthographic" : "perspective" );
		const ScreenProjection projection = MakeCubeProjection( bOrthographic );
		DepthMap               depthMap;
		depthMap.Build( cube.positions, indices, projection, screen );

		// Note: The corner at -1 -1 -1 is the farthest from the camera. It is hidden, with the three edges and faces that meet there
		const std::vector<u32> seen = ModelSelection::FindPositionsInRect( cube, projection, screen, &depthMap, 1e-3f );
		EXPECT_EQ( seen, ( std::vector<u32>{ 1, 2, 3, 4, 5, 6, 7 } ) );
		EXPECT_EQ( ModelSelection::FindEdgesInRect( cube, projection, screen, &depthMap, 1e-3f ).size(), 9u );

		// Note: Each quad is two triangles in order. A face is seen when one of its triangles is the nearest one at some pixel
		std::vector<u32> seenFaces;
		for( const u32 triangle : depthMap.GetSeenTriangles() )
		{
			if( seenFaces.empty() || seenFaces.back() != triangle / 2 )
			{
				seenFaces.push_back( triangle / 2 );
			}
		}
		EXPECT_EQ( seenFaces, ( std::vector<u32>{ 1, 3, 5 } ) );

		EXPECT_EQ( ModelSelection::FindPositionsInRect( cube, projection, screen, nullptr, 0.0f ).size(), 8u );
		EXPECT_EQ( ModelSelection::FindEdgesInRect( cube, projection, screen, nullptr, 0.0f ).size(), 12u );
		EXPECT_EQ( ModelSelection::FindPolygonsInRect( cube, projection, screen ).size(), 6u );
	}
}

TEST( ModelSelectionTests, ARectangleTakesVerticesInsideAndEdgesAndFacesItTouches )
{
	const PolygonMesh      cube       = MakeCube();
	const ScreenProjection projection = MakeCubeProjection( true );

	// Note: A rectangle around the nearest corner, which has parts of three edges and three faces
	Vec2 corner;
	ASSERT_TRUE( projection.Project( cube.positions[6], corner ) );
	BoundingBox2D area;
	area.Add( corner - Vec2( 2.0f, 2.0f ) );
	area.Add( corner + Vec2( 2.0f, 2.0f ) );
	EXPECT_EQ( ModelSelection::FindPositionsInRect( cube, projection, area, nullptr, 0.0f ), ( std::vector<u32>{ 6 } ) );
	const std::vector<PolygonEdge> edges = ModelSelection::FindEdgesInRect( cube, projection, area, nullptr, 0.0f );
	EXPECT_EQ( edges.size(), 3u );
	for( const PolygonEdge& edge : edges )
	{
		EXPECT_TRUE( edge.a == 6 || edge.b == 6 );
	}

	// Note: The three faces at the corner, and the back face behind it, which is also in the rectangle
	const std::vector<u32> faces = ModelSelection::FindPolygonsInRect( cube, projection, area );
	EXPECT_EQ( faces.size(), 4u );
	for( const u32 face : faces )
	{
		const std::vector<u32> corners   = ModelSelection::GetPolygonPositions( cube, face );
		const bool             bAtCorner = std::find( corners.begin(), corners.end(), 6u ) != corners.end();
		const bool             bBehind   = std::find( corners.begin(), corners.end(), 0u ) != corners.end();
		EXPECT_TRUE( bAtCorner || bBehind ) << "face " << face;
	}

	// Note: A rectangle at the side of the cube has nothing
	BoundingBox2D aside;
	aside.Add( Vec2( 0.0f, 0.0f ) );
	aside.Add( Vec2( 3.0f, 3.0f ) );
	EXPECT_TRUE( ModelSelection::FindEdgesInRect( cube, projection, aside, nullptr, 0.0f ).empty() );
	EXPECT_TRUE( ModelSelection::FindPolygonsInRect( cube, projection, aside ).empty() );
}

TEST( ModelSelectionTests, ARectangleInsideAFaceTakesItAndWhatIsBehindItThrough )
{
	const PolygonMesh      cube       = MakeCube();
	const ScreenProjection projection = MakeFlatProjection();

	// Note: Seen straight from +Z, the front and back faces cover the middle of the screen
	BoundingBox2D area;
	area.Add( Vec2( 48.0f, 48.0f ) );
	area.Add( Vec2( 52.0f, 52.0f ) );
	EXPECT_TRUE( ModelSelection::FindPositionsInRect( cube, projection, area, nullptr, 0.0f ).empty() );
	EXPECT_TRUE( ModelSelection::FindEdgesInRect( cube, projection, area, nullptr, 0.0f ).empty() );
	EXPECT_EQ( ModelSelection::FindPolygonsInRect( cube, projection, area ).size(), 2u );
}
