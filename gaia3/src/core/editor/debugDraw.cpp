#include "debugDraw.h"

#include <core/gfx/shader.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>

#include <glad/glad.h>

#include <cstddef>
#include <math.h>

namespace
{
EditorDebugDraw* g_Target = nullptr;

constexpr float kTurn = 2.0f * kPi;

// Note: The lines inside a round shape are fainter than its outline
constexpr float kInsideAlpha = 0.4f;

// Note: For a full circle, and an arc uses its part of them
constexpr int kCircleSegments = 32;

struct DebugVertex
{
	Vec3  position;
	Color color;
};
static_assert( sizeof( DebugVertex ) == 7 * sizeof( float ), "DebugVertex is uploaded as seven floats" );

void Upload( u32 vertexBuffer, const std::vector<DebugVertex>& vertices )
{
	glBindBuffer( GL_ARRAY_BUFFER, vertexBuffer );
	glBufferData( GL_ARRAY_BUFFER, vertices.size() * sizeof( DebugVertex ), vertices.data(), GL_STREAM_DRAW );
}

// Note: Draws center + ( u cos + v sin ) radius, for angles in radians from start to end
void AddArc( EditorDebugDraw& draw, const Vec3& center, const Vec3& u, const Vec3& v, float radius, float start, float end, const Color& color, bool bDepthTest )
{
	const int segments = Max( 1, static_cast<int>( lroundf( static_cast<float>( kCircleSegments ) * fabsf( end - start ) / kTurn ) ) );

	Vec3 previous = center + u * Scalar( cosf( start ) * radius ) + v * Scalar( sinf( start ) * radius );
	for( int i = 1; i <= segments; ++i )
	{
		const float angle = start + ( end - start ) * static_cast<float>( i ) / static_cast<float>( segments );
		const Vec3  next  = center + u * Scalar( cosf( angle ) * radius ) + v * Scalar( sinf( angle ) * radius );
		draw.AddLine( previous, next, color, bDepthTest );
		previous = next;
	}
}

// Note: y goes along the segment, and x and z around it. x is the rotation's own, unless that goes along the segment
void GetAxesAround( const Segment& segment, const Quat& rotation, Vec3& outX, Vec3& outY, Vec3& outZ )
{
	outY = Normalize( segment.b - segment.a );
	GetPerpendicularAxes( outY, outX, outZ );
	const Vec3 right = rotation.Rotate( Vec3::V_Right );
	outX             = NormalizeSafe( right - outY * Scalar( right.Dot( outY ) ), outX );
	outZ             = Cross( outX, outY );
}

// Note: A circle at each end, and four lines between them
void AddTube( EditorDebugDraw& draw, const Segment& segment, const Vec3& x, const Vec3& z, float radius, const Color& circleColor, const Color& lineColor, bool bDepthTest )
{
	AddArc( draw, segment.a, x, z, radius, 0.0f, kTurn, circleColor, bDepthTest );
	AddArc( draw, segment.b, x, z, radius, 0.0f, kTurn, circleColor, bDepthTest );
	for( const Vec3& side : { x, -x, z, -z } )
	{
		draw.AddLine( segment.a + side * Scalar( radius ), segment.b + side * Scalar( radius ), lineColor, bDepthTest );
	}
}

struct Ring
{
	Vec3  center;
	float radius;
};

// Note: The triangles between each ring and the next one, seen from outside when the rings go along y, and x, y and z are right-handed
void AddRings( EditorDebugDraw& draw, const std::vector<Ring>& rings, const Vec3& x, const Vec3& z, const Color& color, bool bDepthTest )
{
	for( int i = 0; i < kCircleSegments; ++i )
	{
		const float angle     = kTurn * static_cast<float>( i ) / static_cast<float>( kCircleSegments );
		const float nextAngle = kTurn * static_cast<float>( i + 1 ) / static_cast<float>( kCircleSegments );
		const Vec3  side      = x * Scalar( cosf( angle ) ) + z * Scalar( sinf( angle ) );
		const Vec3  nextSide  = x * Scalar( cosf( nextAngle ) ) + z * Scalar( sinf( nextAngle ) );
		for( u64 j = 0; j + 1 < rings.size(); ++j )
		{
			const Ring& low  = rings[j];
			const Ring& high = rings[j + 1];
			const Vec3  a    = low.center + side * Scalar( low.radius );
			const Vec3  b    = low.center + nextSide * Scalar( low.radius );
			const Vec3  c    = high.center + side * Scalar( high.radius );
			const Vec3  d    = high.center + nextSide * Scalar( high.radius );

			// Note: A ring without radius is a point, so only one of the triangles has a size
			if( low.radius > 0.0f )
			{
				draw.AddTriangle( a, c, b, color, bDepthTest );
			}
			if( high.radius > 0.0f )
			{
				draw.AddTriangle( c, d, b, color, bDepthTest );
			}
		}
	}
}

// Note: From the lowest point of the round end at a to the highest one of the end at b. With both at the same point, they are a sphere
std::vector<Ring> GetCapsuleRings( const Capsule& capsule, const Vec3& y )
{
	constexpr int kEndRings = kCircleSegments / 4;

	const Vec3&       a      = capsule.segment.a;
	const Vec3&       b      = capsule.segment.b;
	const float       radius = capsule.radius;
	std::vector<Ring> rings;
	rings.push_back( Ring{ a - y * Scalar( radius ), 0.0f } );
	for( int i = 1; i < kEndRings; ++i )
	{
		const float angle = kPi * 0.5f * static_cast<float>( i ) / static_cast<float>( kEndRings );
		rings.push_back( Ring{ a - y * Scalar( cosf( angle ) * radius ), sinf( angle ) * radius } );
	}
	rings.push_back( Ring{ a, radius } );
	if( a != b )
	{
		rings.push_back( Ring{ b, radius } );
	}
	for( int i = kEndRings - 1; i > 0; --i )
	{
		const float angle = kPi * 0.5f * static_cast<float>( i ) / static_cast<float>( kEndRings );
		rings.push_back( Ring{ b + y * Scalar( cosf( angle ) * radius ), sinf( angle ) * radius } );
	}
	rings.push_back( Ring{ b + y * Scalar( radius ), 0.0f } );
	return rings;
}

// Note: From center to the eye, without normalizing. An orthographic eye has a w of 0, and is only a direction
Vec3 GetToEye( const Vec4& eye, const Vec3& center )
{
	return Vec3( eye ) - center * Scalar( eye.w );
}

// Note: The outline of a sphere is a circle a bit nearer to the eye than its center. Only draws the part on the side of outward, or all of it
// when that is zero
void AddSphereOutline( EditorDebugDraw& draw, const Vec3& center, float radius, const Vec3& outward, const Vec4& eye, const Color& color, bool bDepthTest )
{
	const Vec3  toEye  = GetToEye( eye, center );
	const float length = toEye.Length();

	// Note: The cosine of the angle where the outline is. Above 1, the eye is inside
	const float edgeCos = radius * eye.w / length;
	if( !( fabsf( edgeCos ) < 1.0f ) )
		return;

	const Vec3  direction = toEye / Scalar( length );
	const float edgeSin   = sqrtf( 1.0f - edgeCos * edgeCos );
	const Vec3  across    = outward - direction * Scalar( outward.Dot( direction ) );
	const float outside   = edgeCos * outward.Dot( direction );
	Vec3        u;
	Vec3        v;
	float       halfAngle = outside >= 0.0f ? kPi : 0.0f;
	if( across.LengthSq() > eps_12 )
	{
		u         = Normalize( across );
		v         = Cross( direction, u );
		halfAngle = acosf( Clamp( -outside / ( edgeSin * outward.Dot( u ) ), -1.0f, 1.0f ) );
	}
	else
	{
		GetPerpendicularAxes( direction, u, v );
	}

	if( halfAngle > 0.0f )
	{
		AddArc( draw, center + direction * Scalar( radius * edgeCos ), u, v, radius * edgeSin, -halfAngle, halfAngle, color, bDepthTest );
	}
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

void EditorDebugDraw::AddBox( const BoundingBox& box, const Matrix44& transform, const Color& color, bool bDepthTest, bool bSolid )
{
	if( box.IsEmpty() )
		return;

	Vec3 vertices[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( box.min, box.max, vertices );
	for( Vec3& vertex : vertices )
	{
		vertex = TransformPoint( transform, vertex );
	}

	if( bSolid )
	{
		for( const auto& triangle : BoxTopology::kTriangles )
		{
			AddTriangle( vertices[triangle[0]], vertices[triangle[1]], vertices[triangle[2]], color, bDepthTest );
		}
		return;
	}

	for( const auto& edge : BoxTopology::kEdges )
	{
		AddLine( vertices[edge[0]], vertices[edge[1]], color, bDepthTest );
	}
}

void EditorDebugDraw::AddAxisAlignedBox( const AxisAlignedBox& box, const Color& color, bool bDepthTest, bool bSolid )
{
	AddBox( BoundingBox{ box.GetMin(), box.GetMax() }, Matrix44(), color, bDepthTest, bSolid );
}

void EditorDebugDraw::AddOrientedBox( const OrientedBox& box, const Color& color, bool bDepthTest, bool bSolid )
{
	AddBox( BoundingBox{ -Vec3::V_One, Vec3::V_One }, box.GetMatrix(), color, bDepthTest, bSolid );
}

void EditorDebugDraw::AddSphere( const Sphere& sphere, const Quat& rotation, const Color& color, bool bDepthTest, bool bSolid )
{
	const Vec3    x = rotation.Rotate( Vec3::V_Right );
	const Vec3    y = rotation.Rotate( Vec3::V_Up );
	const Vec3    z = rotation.Rotate( Vec3::V_Back );
	const Capsule capsule( Segment( sphere.center, sphere.center ), sphere.radius );
	if( bSolid )
	{
		AddRings( *this, GetCapsuleRings( capsule, y ), x, z, color, bDepthTest );
		return;
	}

	const Color inside = color.WithAlpha( color.a * kInsideAlpha );
	AddArc( *this, sphere.center, x, y, sphere.radius, 0.0f, kTurn, inside, bDepthTest );
	AddArc( *this, sphere.center, y, z, sphere.radius, 0.0f, kTurn, inside, bDepthTest );
	AddArc( *this, sphere.center, z, x, sphere.radius, 0.0f, kTurn, inside, bDepthTest );
	m_Outlines.push_back( Outline{ capsule, color, bDepthTest } );
}

void EditorDebugDraw::AddCapsule( const Capsule& capsule, const Quat& rotation, const Color& color, bool bDepthTest, bool bSolid )
{
	const Vec3& a = capsule.segment.a;
	const Vec3& b = capsule.segment.b;
	if( a.DistanceSq( b ) <= 0.0f )
	{
		AddSphere( Sphere( a, capsule.radius ), rotation, color, bDepthTest, bSolid );
		return;
	}

	Vec3 x;
	Vec3 y;
	Vec3 z;
	GetAxesAround( capsule.segment, rotation, x, y, z );
	if( bSolid )
	{
		AddRings( *this, GetCapsuleRings( capsule, y ), x, z, color, bDepthTest );
		return;
	}

	const float radius = capsule.radius;
	const Color inside = color.WithAlpha( color.a * kInsideAlpha );
	AddTube( *this, capsule.segment, x, z, radius, inside, inside, bDepthTest );
	AddArc( *this, b, x, y, radius, 0.0f, kPi, inside, bDepthTest );
	AddArc( *this, b, z, y, radius, 0.0f, kPi, inside, bDepthTest );
	AddArc( *this, a, x, -y, radius, 0.0f, kPi, inside, bDepthTest );
	AddArc( *this, a, z, -y, radius, 0.0f, kPi, inside, bDepthTest );
	m_Outlines.push_back( Outline{ capsule, color, bDepthTest } );
}

void EditorDebugDraw::AddCylinder( const Cylinder& cylinder, const Quat& rotation, const Color& color, bool bDepthTest, bool bSolid )
{
	Vec3 x;
	Vec3 y;
	Vec3 z;
	GetAxesAround( cylinder.segment, rotation, x, y, z );
	if( bSolid )
	{
		const Vec3& a = cylinder.segment.a;
		const Vec3& b = cylinder.segment.b;
		AddRings( *this, { Ring{ a, 0.0f }, Ring{ a, cylinder.radius }, Ring{ b, cylinder.radius }, Ring{ b, 0.0f } }, x, z, color, bDepthTest );
		return;
	}

	AddTube( *this, cylinder.segment, x, z, cylinder.radius, color, color.WithAlpha( color.a * kInsideAlpha ), bDepthTest );
	m_Outlines.push_back( Outline{ Capsule( cylinder.segment, cylinder.radius ), color, bDepthTest, false } );
}

void EditorDebugDraw::AddConvexHull( const ConvexHull& hull, const Matrix44& transform, const Color& color, bool bDepthTest, bool bSolid )
{
	const HalfEdgeMesh& mesh = hull.GetMesh();
	if( bSolid )
	{
		for( u32 face = 0; face < mesh.GetFaceCount(); ++face )
		{
			const std::vector<Vec3> points = mesh.GetFacePoints( face );
			const Vec3              first  = TransformPoint( transform, points[0] );
			for( u64 i = 2; i < points.size(); ++i )
			{
				AddTriangle( first, TransformPoint( transform, points[i - 1] ), TransformPoint( transform, points[i] ), color, bDepthTest );
			}
		}
		return;
	}

	// Note: Each edge has two half-edges, and only one of them is drawn
	for( u32 i = 0; i < mesh.GetHalfEdgeCount(); ++i )
	{
		if( i < mesh.GetHalfEdge( i ).twin )
		{
			const Vec3 from = TransformPoint( transform, mesh.GetCorner( mesh.GetHalfEdge( i ).corner ) );
			AddLine( from, TransformPoint( transform, mesh.GetCorner( mesh.GetEndCorner( i ) ) ), color, bDepthTest );
		}
	}
}

void EditorDebugDraw::AddOutlines( const Matrix44& viewProjection )
{
	if( !viewProjection.IsInvertible() )
	{
		m_Outlines.clear();
		return;
	}

	// Note: The eye is the only point whose x, y and w are all 0 once projected
	const Vec4 eye = Inverse( viewProjection ) * Vec4( 0.0f, 0.0f, 1.0f, 0.0f );
	for( const Outline& outline : m_Outlines )
	{
		const Vec3& a      = outline.capsule.segment.a;
		const Vec3& b      = outline.capsule.segment.b;
		const float radius = outline.capsule.radius;
		const Vec3  y      = NormalizeSafe( b - a );
		if( outline.bRoundEnds )
		{
			AddSphereOutline( *this, a, radius, -y, eye, outline.color, outline.bDepthTest );
			if( y != Vec3::V_Zero )
			{
				AddSphereOutline( *this, b, radius, y, eye, outline.color, outline.bDepthTest );
			}
		}
		if( y == Vec3::V_Zero )
			continue;

		// Note: The two lines of the outline between the ends. There are none when looking along the cylinder or capsule
		const Vec3  toEye   = GetToEye( eye, a );
		const Vec3  across  = toEye - y * Scalar( toEye.Dot( y ) );
		const float length  = across.Length();
		const float edgeCos = radius * eye.w / length;
		if( !( fabsf( edgeCos ) < 1.0f ) )
			continue;

		const Vec3 direction = across / Scalar( length );
		const Vec3 side      = Cross( y, direction ) * Scalar( sqrtf( 1.0f - edgeCos * edgeCos ) );
		for( const Vec3& edge : { side, -side } )
		{
			const Vec3 offset = ( direction * Scalar( edgeCos ) + edge ) * Scalar( radius );
			AddLine( a + offset, b + offset, outline.color, outline.bDepthTest );
		}
	}
	m_Outlines.clear();
}

void EditorDebugDraw::AddFrustum( const Frustum& frustum, const Color& color, bool bDepthTest )
{
	for( const auto& edge : BoxTopology::kEdges )
	{
		AddLine( frustum.corners[edge[0]], frustum.corners[edge[1]], color, bDepthTest );
	}
}

void EditorDebugDraw::AddRay( const Ray& ray, float length, const Color& color, bool bDepthTest )
{
	// Note: The length and width of the arrowhead, compared to the length of the ray
	constexpr float kHeadLength = 0.1f;
	constexpr float kHeadWidth  = 0.04f;

	const Vec3 tip = ray.GetPoint( length );
	AddLine( ray.origin, tip, color, bDepthTest );

	Vec3 x;
	Vec3 z;
	GetPerpendicularAxes( ray.direction, x, z );
	const Vec3 back = ray.GetPoint( length * ( 1.0f - kHeadLength ) );
	for( const Vec3& side : { x, -x, z, -z } )
	{
		AddLine( tip, back + side * Scalar( length * kHeadWidth ), color, bDepthTest );
	}
}

void EditorDebugDraw::AddPlane( const Plane& plane, const Vec3& center, float size, const Color& color, bool bDepthTest )
{
	// Note: The length of the normal, compared to the size
	constexpr float kNormalLength = 0.25f;

	const Vec3 middle = center - plane.normal * Scalar( plane.GetSignedDistance( center ) );
	Vec3       x;
	Vec3       z;
	GetPerpendicularAxes( plane.normal, x, z );
	x *= Scalar( size * 0.5f );
	z *= Scalar( size * 0.5f );

	const Vec3 corners[4] = { middle - x - z, middle + x - z, middle + x + z, middle - x + z };
	for( int i = 0; i < 4; ++i )
	{
		AddLine( corners[i], corners[( i + 1 ) % 4], color, bDepthTest );
	}
	AddLine( middle, middle + plane.normal * Scalar( size * kNormalLength ), color, bDepthTest );

	// Note: Each dash is as long as the gap after it, compared to the side
	constexpr int   kDashes     = 5;
	constexpr float kDashLength = 0.07f;
	for( int i = 0; i < 4; ++i )
	{
		const Vec3 side = corners[( i + 1 ) % 4] - corners[i];
		for( int j = 0; j < kDashes; ++j )
		{
			const Color faded = color.WithAlpha( color.a * ( 1.0f - static_cast<float>( j ) / static_cast<float>( kDashes ) ) );
			const Vec3  start = side * Scalar( kDashLength * static_cast<float>( 2 * j + 1 ) );
			const Vec3  end   = start + side * Scalar( kDashLength );
			AddLine( corners[( i + 1 ) % 4] + start, corners[( i + 1 ) % 4] + end, faded, bDepthTest );
			AddLine( corners[i] - start, corners[i] - end, faded, bDepthTest );
		}
	}
}

void EditorDebugDraw::Clear()
{
	m_DepthTestedLines.clear();
	m_OverlayLines.clear();
	m_DepthTestedTriangles.clear();
	m_OverlayTriangles.clear();
	m_Outlines.clear();
}

void EditorDebugDraw::Render( const Matrix44& viewProjection, const Shader* shader )
{
	AddOutlines( viewProjection );
	if( m_DepthTestedLines.empty() && m_OverlayLines.empty() && m_DepthTestedTriangles.empty() && m_OverlayTriangles.empty() )
		return;

	if( shader == nullptr )
	{
		Clear();
		return;
	}

	if( m_VertexArray == 0 )
	{
		// Note: Must match the attribute locations in shaders/debugDraw.glsl
		constexpr u32 kPositionAttribute = 0;
		constexpr u32 kColorAttribute    = 1;

		glGenVertexArrays( 1, &m_VertexArray );
		glGenBuffers( 1, &m_VertexBuffer );

		glBindVertexArray( m_VertexArray );
		glBindBuffer( GL_ARRAY_BUFFER, m_VertexBuffer );
		glVertexAttribPointer( kPositionAttribute, 3, GL_FLOAT, GL_FALSE, sizeof( DebugVertex ), reinterpret_cast<const void*>( offsetof( DebugVertex, position ) ) );
		glEnableVertexAttribArray( kPositionAttribute );
		glVertexAttribPointer( kColorAttribute, 4, GL_FLOAT, GL_FALSE, sizeof( DebugVertex ), reinterpret_cast<const void*>( offsetof( DebugVertex, color ) ) );
		glEnableVertexAttribArray( kColorAttribute );
	}

	shader->Use();
	shader->SetMatrix44( "u_ViewProjection", viewProjection );
	glBindVertexArray( m_VertexArray );

	// Note: LEQUAL also draws the shapes that are exactly on a surface
	glDepthFunc( GL_LEQUAL );
	glDisable( GL_CULL_FACE );

	// Note: Opaque triangles write depth, so a solid shape hides what is behind it. Lines and see-through triangles only test it, and aren't
	// sorted
	std::vector<Triangle> opaqueTriangles;
	std::vector<Triangle> translucentTriangles;
	for( const Triangle& triangle : m_DepthTestedTriangles )
	{
		( triangle.color.a >= 1.0f ? opaqueTriangles : translucentTriangles ).push_back( triangle );
	}
	glDepthMask( GL_TRUE );
	DrawTriangles( opaqueTriangles );
	glDepthMask( GL_FALSE );

	// Note: Keeps the alpha of the target, or the Viewport would become see-through
	glEnable( GL_BLEND );
	glBlendFuncSeparate( GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE );
	DrawTriangles( translucentTriangles );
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

	Clear();
}

void debugDraw::SetTarget( EditorDebugDraw* target )
{
	g_Target = target;
}

void debugDraw::DrawLine( const Vec3& from, const Vec3& to, const Color& color, bool bDepthTest )
{
	if( g_Target != nullptr )
	{
		g_Target->AddLine( from, to, color, bDepthTest );
	}
}

void debugDraw::DrawTriangle( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, bool bDepthTest )
{
	if( g_Target != nullptr )
	{
		g_Target->AddTriangle( a, b, c, color, bDepthTest );
	}
}

void debugDraw::DrawBox( const BoundingBox& box, const Matrix44& transform, const Color& color, bool bDepthTest, bool bSolid )
{
	if( g_Target != nullptr )
	{
		g_Target->AddBox( box, transform, color, bDepthTest, bSolid );
	}
}

void debugDraw::DrawAxisAlignedBox( const AxisAlignedBox& box, const Color& color, bool bDepthTest, bool bSolid )
{
	if( g_Target != nullptr )
	{
		g_Target->AddAxisAlignedBox( box, color, bDepthTest, bSolid );
	}
}

void debugDraw::DrawOrientedBox( const OrientedBox& box, const Color& color, bool bDepthTest, bool bSolid )
{
	if( g_Target != nullptr )
	{
		g_Target->AddOrientedBox( box, color, bDepthTest, bSolid );
	}
}

void debugDraw::DrawSphere( const Sphere& sphere, const Color& color, bool bDepthTest, bool bSolid )
{
	DrawSphere( sphere, Quat::V_Identity, color, bDepthTest, bSolid );
}

void debugDraw::DrawSphere( const Sphere& sphere, const Quat& rotation, const Color& color, bool bDepthTest, bool bSolid )
{
	if( g_Target != nullptr )
	{
		g_Target->AddSphere( sphere, rotation, color, bDepthTest, bSolid );
	}
}

void debugDraw::DrawCapsule( const Capsule& capsule, const Color& color, bool bDepthTest, bool bSolid )
{
	DrawCapsule( capsule, Quat::V_Identity, color, bDepthTest, bSolid );
}

void debugDraw::DrawCapsule( const Capsule& capsule, const Quat& rotation, const Color& color, bool bDepthTest, bool bSolid )
{
	if( g_Target != nullptr )
	{
		g_Target->AddCapsule( capsule, rotation, color, bDepthTest, bSolid );
	}
}

void debugDraw::DrawCylinder( const Cylinder& cylinder, const Quat& rotation, const Color& color, bool bDepthTest, bool bSolid )
{
	if( g_Target != nullptr )
	{
		g_Target->AddCylinder( cylinder, rotation, color, bDepthTest, bSolid );
	}
}

void debugDraw::DrawConvexHull( const ConvexHull& hull, const Matrix44& transform, const Color& color, bool bDepthTest, bool bSolid )
{
	if( g_Target != nullptr )
	{
		g_Target->AddConvexHull( hull, transform, color, bDepthTest, bSolid );
	}
}

void debugDraw::DrawFrustum( const Frustum& frustum, const Color& color, bool bDepthTest )
{
	if( g_Target != nullptr )
	{
		g_Target->AddFrustum( frustum, color, bDepthTest );
	}
}

void debugDraw::DrawRay( const Ray& ray, float length, const Color& color, bool bDepthTest )
{
	if( g_Target != nullptr )
	{
		g_Target->AddRay( ray, length, color, bDepthTest );
	}
}

void debugDraw::DrawPlane( const Plane& plane, const Vec3& center, float size, const Color& color, bool bDepthTest )
{
	if( g_Target != nullptr )
	{
		g_Target->AddPlane( plane, center, size, color, bDepthTest );
	}
}
