#include "debugDraw.h"

#include <core/app.h>
#include <core/log.h>
#include <editor/editorShell.h>
#include <gfx/shader.h>

#include <glad/glad.h>

#include <cstddef>

namespace
{
constexpr const char* kDebugDrawShaderName = "debugDraw";

// Note: Must match the attribute locations in shaders/debugDraw.glsl
constexpr u32 kPositionAttribute = 0;
constexpr u32 kColorAttribute    = 1;

struct DebugVertex
{
	Vec3 position;
	Color color;
};
static_assert( sizeof( DebugVertex ) == 7 * sizeof( float ), "DebugVertex is uploaded as seven floats" );

// Note: Corner pairs of the box's edges, in the order AABB::GetCorners gives them: the min z face, the max z face,
// then the four along z
constexpr int kBoxEdges[12][2] = {
    { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 }, { 4, 5 }, { 5, 6 }, { 6, 7 }, { 7, 4 }, { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 },
};

// Note: The box's faces as two triangles each: min z, max z, min x, max x, min y, max y
constexpr int kBoxTriangles[12][3] = {
    { 0, 2, 1 }, { 0, 3, 2 }, { 4, 5, 6 }, { 4, 6, 7 }, { 0, 4, 7 }, { 0, 7, 3 },
    { 1, 2, 6 }, { 1, 6, 5 }, { 0, 1, 5 }, { 0, 5, 4 }, { 3, 7, 6 }, { 3, 6, 2 },
};

void Upload( u32 vertexBuffer, const std::vector<DebugVertex>& vertices )
{
	glBindBuffer( GL_ARRAY_BUFFER, vertexBuffer );
	glBufferData( GL_ARRAY_BUFFER, vertices.size() * sizeof( DebugVertex ), vertices.data(), GL_STREAM_DRAW );
}
} // namespace

void EditorDebugDraw::AddLine( const Vec3& from, const Vec3& to, const Color& color, bool bDepthTest )
{
	std::vector<Line>& lines = bDepthTest ? m_DepthTestedLines : m_OverlayLines;
	lines.push_back( Line{ from, to, color } );
}

void EditorDebugDraw::AddTriangle( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, bool bDepthTest )
{
	std::vector<Triangle>& triangles = bDepthTest ? m_DepthTestedTriangles : m_OverlayTriangles;
	triangles.push_back( Triangle{ a, b, c, color } );
}

void EditorDebugDraw::AddBox( const AABB& box, const Matrix44& transform, const Color& color, bool bDepthTest, bool bSolid )
{
	if( box.IsEmpty() )
		return;

	Vec3 corners[8];
	box.GetCorners( corners );
	for( Vec3& corner : corners )
	{
		corner = Vec3( transform * Vec4( corner, 1.0f ) );
	}

	if( bSolid )
	{
		for( const auto& triangle : kBoxTriangles )
		{
			AddTriangle( corners[triangle[0]], corners[triangle[1]], corners[triangle[2]], color, bDepthTest );
		}
		return;
	}

	for( const auto& edge : kBoxEdges )
	{
		AddLine( corners[edge[0]], corners[edge[1]], color, bDepthTest );
	}
}

void EditorDebugDraw::Clear()
{
	m_DepthTestedLines.clear();
	m_OverlayLines.clear();
	m_DepthTestedTriangles.clear();
	m_OverlayTriangles.clear();
}

void EditorDebugDraw::Render( const Matrix44& viewProjection )
{
	if( m_DepthTestedLines.empty() && m_OverlayLines.empty() && m_DepthTestedTriangles.empty() && m_OverlayTriangles.empty() )
		return;

	if( m_Shader == nullptr )
	{
		m_Shader = App::GetSession().GetResourceManager().FindResource<Shader>( kDebugDrawShaderName, true );
		if( m_Shader == nullptr )
		{
			// Note: Reported once, it is looked up again every frame in case it becomes available
			if( !m_bReportedShader )
			{
				GAIA_ERROR( "EditorDebugDraw: the {} shader is not available, debug shapes are not drawn", kDebugDrawShaderName );
				m_bReportedShader = true;
			}
			Clear();
			return;
		}
	}

	if( m_VertexArray == 0 )
	{
		glGenVertexArrays( 1, &m_VertexArray );
		glGenBuffers( 1, &m_VertexBuffer );

		glBindVertexArray( m_VertexArray );
		glBindBuffer( GL_ARRAY_BUFFER, m_VertexBuffer );
		glVertexAttribPointer( kPositionAttribute, 3, GL_FLOAT, GL_FALSE, sizeof( DebugVertex ), reinterpret_cast<const void*>( offsetof( DebugVertex, position ) ) );
		glEnableVertexAttribArray( kPositionAttribute );
		glVertexAttribPointer( kColorAttribute, 4, GL_FLOAT, GL_FALSE, sizeof( DebugVertex ), reinterpret_cast<const void*>( offsetof( DebugVertex, color ) ) );
		glEnableVertexAttribArray( kColorAttribute );
	}

	m_Shader->Use();
	m_Shader->SetMatrix44( "u_ViewProjection", viewProjection );
	glBindVertexArray( m_VertexArray );

	// Note: Shapes read the scene's depth but don't write their own, so they never hide each other. LEQUAL keeps a shape
	// lying on a surface, like a normal's first pixel. Triangles show both sides, whichever way they wind
	glDepthMask( GL_FALSE );
	glDepthFunc( GL_LEQUAL );
	glDisable( GL_CULL_FACE );

	// Note: Colours blend by their alpha. The target's own alpha is kept, or the Viewport image would turn see-through
	glEnable( GL_BLEND );
	glBlendFuncSeparate( GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE );
	DrawTriangles( m_DepthTestedTriangles );
	DrawLines( m_DepthTestedLines );

	glDisable( GL_DEPTH_TEST );
	DrawTriangles( m_OverlayTriangles );
	DrawLines( m_OverlayLines );

	glDisable( GL_BLEND );
	glEnable( GL_DEPTH_TEST );
	glEnable( GL_CULL_FACE );
	glDepthFunc( GL_LESS );
	glDepthMask( GL_TRUE );
	glBindVertexArray( 0 );

	Clear();
}

void EditorDebugDraw::DrawLines( const std::vector<Line>& lines ) const
{
	if( lines.empty() )
		return;

	std::vector<DebugVertex> vertices;
	vertices.reserve( lines.size() * 2 );
	for( const Line& line : lines )
	{
		vertices.push_back( DebugVertex{ line.from, line.color } );
		vertices.push_back( DebugVertex{ line.to, line.color } );
	}

	Upload( m_VertexBuffer, vertices );
	glDrawArrays( GL_LINES, 0, static_cast<int>( vertices.size() ) );
}

void EditorDebugDraw::DrawTriangles( const std::vector<Triangle>& triangles ) const
{
	if( triangles.empty() )
		return;

	std::vector<DebugVertex> vertices;
	vertices.reserve( triangles.size() * 3 );
	for( const Triangle& triangle : triangles )
	{
		vertices.push_back( DebugVertex{ triangle.a, triangle.color } );
		vertices.push_back( DebugVertex{ triangle.b, triangle.color } );
		vertices.push_back( DebugVertex{ triangle.c, triangle.color } );
	}

	Upload( m_VertexBuffer, vertices );
	glDrawArrays( GL_TRIANGLES, 0, static_cast<int>( vertices.size() ) );
}

void EditorDebugDraw::Destroy()
{
	if( m_VertexArray != 0 )
	{
		glDeleteBuffers( 1, &m_VertexBuffer );
		glDeleteVertexArrays( 1, &m_VertexArray );
		m_VertexBuffer = 0;
		m_VertexArray  = 0;
	}

	m_Shader.reset();
	Clear();
}

void debugDraw::DrawLine( const Vec3& from, const Vec3& to, const Color& color, bool bDepthTest )
{
	if( EditorShell* editor = App::GetEditor() )
	{
		editor->GetDebugDraw().AddLine( from, to, color, bDepthTest );
	}
}

void debugDraw::DrawTriangle( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, bool bDepthTest )
{
	if( EditorShell* editor = App::GetEditor() )
	{
		editor->GetDebugDraw().AddTriangle( a, b, c, color, bDepthTest );
	}
}

void debugDraw::DrawBox( const AABB& box, const Matrix44& transform, const Color& color, bool bDepthTest, bool bSolid )
{
	if( EditorShell* editor = App::GetEditor() )
	{
		editor->GetDebugDraw().AddBox( box, transform, color, bDepthTest, bSolid );
	}
}
