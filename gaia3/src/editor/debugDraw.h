#pragma once

#include <core/types.h>
#include <gfx/color.h>
#include <math/geometry/boundingBox.h>
#include <math/matrix.h>
#include <math/vector.h>

#include <vector>

class Shader;

// Shapes logged during a frame and drawn once over the scene, then forgotten. Shapes that test depth hide
// behind surfaces, the others show through everything. Triangles are drawn before lines, so outlines stay on
// top, and colors blend in the order the shapes were added
class EditorDebugDraw
{
public:
	struct Line
	{
		Vec3  from;
		Vec3  to;
		Color color;
	};

	struct Triangle
	{
		Vec3  a;
		Vec3  b;
		Vec3  c;
		Color color;
	};

	void AddLine( const Vec3& from, const Vec3& to, const Color& color, bool bDepthTest = true );
	void AddTriangle( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, bool bDepthTest = true );

	void AddBox( const BoundingBox& box, const Matrix44& transform, const Color& color, bool bDepthTest = true, bool bSolid = false );

	const std::vector<Line>&     GetLines( bool bDepthTest ) const { return bDepthTest ? m_DepthTestedLines : m_OverlayLines; }
	const std::vector<Triangle>& GetTriangles( bool bDepthTest ) const { return bDepthTest ? m_DepthTestedTriangles : m_OverlayTriangles; }
	void                         Clear();

	// Note: Needs the OpenGL context, the bound framebuffer holds the scene's depth
	void Render( const Matrix44& viewProjection );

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

// Draws debug shapes from anywhere for one frame, nothing without an editor
namespace debugDraw
{
void DrawLine( const Vec3& from, const Vec3& to, const Color& color, bool bDepthTest = true );
void DrawTriangle( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, bool bDepthTest = true );

void DrawBox( const BoundingBox& box, const Matrix44& transform, const Color& color, bool bDepthTest = true, bool bSolid = false );
} // namespace debugDraw
