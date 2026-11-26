#include <core/app.h>
#include <editor/debugDraw.h>
#include <math/transform.h>
#include <math/vectorTransforms.h>

#include <gtest/gtest.h>

#include <math.h>
#include <vector>

TEST( EditorDebugDrawTests, LinesGoToTheirDepthList )
{
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddLine( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Color::V_Red );
	editorDebugDraw.AddLine( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ), Color( 0.0f, 1.0f, 0.0f, 0.5f ), false );
	editorDebugDraw.AddLine( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ), Color::V_Blue, true );

	// Note: Depth testing is the default
	ASSERT_EQ( editorDebugDraw.GetLines( true ).size(), 2u );
	ASSERT_EQ( editorDebugDraw.GetLines( false ).size(), 1u );
	EXPECT_TRUE( editorDebugDraw.GetLines( true )[1].to == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( editorDebugDraw.GetLines( false )[0].color == Color( 0.0f, 1.0f, 0.0f, 0.5f ) );
}

TEST( EditorDebugDrawTests, ClearForgetsEveryLine )
{
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddLine( Vec3::V_Zero, Vec3::V_One, Color::V_White );
	editorDebugDraw.AddLine( Vec3::V_Zero, Vec3::V_One, Color::V_White, false );

	editorDebugDraw.Clear();

	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );
	EXPECT_TRUE( editorDebugDraw.GetLines( false ).empty() );
}

TEST( EditorDebugDrawTests, RenderingNothingNeedsNoContext )
{
	// Note: Returns before touching OpenGL, so editors without shapes cost nothing
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.Render( Matrix44() );
	editorDebugDraw.Destroy();
	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );
}

TEST( EditorDebugDrawTests, TrianglesGoToTheirDepthList )
{
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddTriangle( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ), Color::V_Red );
	editorDebugDraw.AddTriangle( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ), Color::V_Green, false );

	ASSERT_EQ( editorDebugDraw.GetTriangles( true ).size(), 1u );
	ASSERT_EQ( editorDebugDraw.GetTriangles( false ).size(), 1u );
	EXPECT_TRUE( editorDebugDraw.GetTriangles( false )[0].c == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );

	editorDebugDraw.Clear();
	EXPECT_TRUE( editorDebugDraw.GetTriangles( true ).empty() );
	EXPECT_TRUE( editorDebugDraw.GetTriangles( false ).empty() );
}

TEST( EditorDebugDrawTests, AWireBoxIsItsTwelveEdges )
{
	AABB box;
	box.Add( Vec3( -1.0f, -1.0f, -1.0f ) );
	box.Add( Vec3( 1.0f, 1.0f, 1.0f ) );

	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddBox( box, Matrix44(), Color::V_White, false );

	// Note: Every edge is two units long and runs along one axis
	const std::vector<EditorDebugDraw::Line>& lines = editorDebugDraw.GetLines( false );
	ASSERT_EQ( lines.size(), 12u );
	for( const EditorDebugDraw::Line& line : lines )
	{
		EXPECT_FLOAT_EQ( ( line.to - line.from ).LengthSq(), 4.0f );
	}
	EXPECT_TRUE( editorDebugDraw.GetTriangles( false ).empty() );
}

TEST( EditorDebugDrawTests, ASolidBoxIsItsSixFacesAsTriangles )
{
	AABB box;
	box.Add( Vec3( 0.0f, 0.0f, 0.0f ) );
	box.Add( Vec3( 1.0f, 2.0f, 3.0f ) );

	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddBox( box, Matrix44(), Color::V_White, true, true );

	const std::vector<EditorDebugDraw::Triangle>& triangles = editorDebugDraw.GetTriangles( true );
	ASSERT_EQ( triangles.size(), 12u );
	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );

	// Note: The triangles cover the whole surface, 2 * ( 1 * 2 + 2 * 3 + 1 * 3 ) = 22
	float area = 0.0f;
	for( const EditorDebugDraw::Triangle& triangle : triangles )
	{
		area += sqrtf( Cross( triangle.b - triangle.a, triangle.c - triangle.a ).LengthSq() ) * 0.5f;
	}
	EXPECT_NEAR( area, 22.0f, 0.001f );
}

TEST( EditorDebugDrawTests, BoxesFollowTheirTransform )
{
	AABB box;
	box.Add( Vec3( 0.0f, 0.0f, 0.0f ) );
	box.Add( Vec3( 1.0f, 1.0f, 1.0f ) );

	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddBox( box, Transform( Vec3( 10.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ).ToMatrix44(), Color::V_White );

	AABB drawn;
	for( const EditorDebugDraw::Line& line : editorDebugDraw.GetLines( true ) )
	{
		drawn.Add( line.from );
		drawn.Add( line.to );
	}
	EXPECT_TRUE( drawn.min == Vec3( 10.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( drawn.max == Vec3( 12.0f, 2.0f, 2.0f ) );
}

TEST( EditorDebugDrawTests, AnEmptyBoxAddsNothing )
{
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddBox( AABB(), Matrix44(), Color::V_White );
	editorDebugDraw.AddBox( AABB(), Matrix44(), Color::V_White, true, true );

	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );
	EXPECT_TRUE( editorDebugDraw.GetTriangles( true ).empty() );
}

TEST( DebugDrawTests, DrawingWithoutAnEditorDoesNothing )
{
	// Note: Games without an editor can leave their debug shapes in
	ASSERT_EQ( App::GetEditor(), nullptr );
	debugDraw::DrawLine( Vec3::V_Zero, Vec3::V_One, Color::V_White );
	debugDraw::DrawTriangle( Vec3::V_Zero, Vec3::V_One, Vec3::V_Up, Color::V_White.WithAlpha( 0.25f ), false );
	debugDraw::DrawBox( AABB(), Matrix44(), Color::V_White, true, true );
}
