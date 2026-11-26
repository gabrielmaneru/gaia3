#pragma once

#include <core/types.h>
#include <gfx/color.h>
#include <math/boundingBox.h>
#include <math/matrix.h>
#include <math/vector.h>

#include <vector>

class Shader;

// Note: Shapes logged during a frame and drawn once over the rendered scene, then forgotten, so whatever should stay on
// screen is logged again every frame. Shapes that test depth hide behind the scene's surfaces, like a normal behind a
// wall, the others show through everything, like a selection outline. Lines are one pixel wide, triangles are filled
// with a flat colour on both sides and drawn before the lines, so outlines stay on top of fills. Colours blend by their
// alpha, in the order the shapes were added rather than by distance
class EditorDebugDraw
{
public:
	struct Line
	{
		Vec3 from;
		Vec3 to;
		Color color;
	};

	struct Triangle
	{
		Vec3 a;
		Vec3 b;
		Vec3 c;
		Color color;
	};

	void AddLine( const Vec3& from, const Vec3& to, const Color& color, bool bDepthTest = true );
	void AddTriangle( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, bool bDepthTest = true );

	// Note: The box moved by transform, as its 12 edges, or as its 6 faces filled when bSolid is true. An empty box adds
	// nothing
	void AddBox( const AABB& box, const Matrix44& transform, const Color& color, bool bDepthTest = true, bool bSolid = false );

	const std::vector<Line>&     GetLines( bool bDepthTest ) const { return bDepthTest ? m_DepthTestedLines : m_OverlayLines; }
	const std::vector<Triangle>& GetTriangles( bool bDepthTest ) const { return bDepthTest ? m_DepthTestedTriangles : m_OverlayTriangles; }
	void                         Clear();

	// Note: Draws the shapes into the bound framebuffer, which holds the scene's depth, then clears them. Needs the
	// OpenGL context
	void Render( const Matrix44& viewProjection );

	// Note: Frees the GPU buffers, call while the OpenGL context is alive
	void Destroy();

private:
	void DrawLines( const std::vector<Line>& lines ) const;
	void DrawTriangles( const std::vector<Triangle>& triangles ) const;

	std::vector<Line>     m_DepthTestedLines;
	std::vector<Line>     m_OverlayLines;
	std::vector<Triangle> m_DepthTestedTriangles;
	std::vector<Triangle> m_OverlayTriangles;

	shared<Shader> m_Shader;
	bool           m_bReportedShader = false;
	u32            m_VertexArray     = 0;
	u32            m_VertexBuffer    = 0;
};

// Note: Draws debug shapes from anywhere, like a component's Update, into the editor's EditorDebugDraw. Like it, they
// last one frame. Without an editor, as in a game run without one, nothing is drawn
namespace debugDraw
{
void DrawLine( const Vec3& from, const Vec3& to, const Color& color, bool bDepthTest = true );
void DrawTriangle( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, bool bDepthTest = true );

// Note: Wire edges by default, filled faces when bSolid is true
void DrawBox( const AABB& box, const Matrix44& transform, const Color& color, bool bDepthTest = true, bool bSolid = false );
} // namespace debugDraw
