#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/quaternion.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/capsule.h>
#include <core/math/shapes/convexHull.h>
#include <core/math/shapes/cylinder.h>
#include <core/math/shapes/frustum.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/plane.h>
#include <core/math/shapes/ray.h>
#include <core/math/shapes/sphere.h>
#include <core/math/vector.h>
#include <core/system/types.h>
#include <core/utils/color.h>

#include <vector>

class Shader;

// The shapes added during a frame, which are drawn over the scene once and then forgotten. Shapes that test depth hide behind surfaces, and
// the others show through everything. Triangles are drawn before lines, so that outlines stay on top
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

	// Note: A solid shape is only its triangles, without lines
	void AddBox( const BoundingBox& box, const Matrix44& transform, const Color& color, bool bDepthTest = true, bool bSolid = false );
	void AddAxisAlignedBox( const AxisAlignedBox& box, const Color& color, bool bDepthTest = true, bool bSolid = false );
	void AddOrientedBox( const OrientedBox& box, const Color& color, bool bDepthTest = true, bool bSolid = false );

	// Note: Its outline and, fainter, a circle around each of its axes, which shows how it turns
	void AddSphere( const Sphere& sphere, const Quat& rotation, const Color& color, bool bDepthTest = true, bool bSolid = false );
	void AddSphere( const Sphere& sphere, const Color& color, bool bDepthTest = true, bool bSolid = false ) { AddSphere( sphere, Quat::V_Identity, color, bDepthTest, bSolid ); }

	// Note: Its outline and, fainter, a circle at each end, four lines between them and two half circles over each end. rotation only turns those
	// around the segment
	void AddCapsule( const Capsule& capsule, const Quat& rotation, const Color& color, bool bDepthTest = true, bool bSolid = false );
	void AddCapsule( const Capsule& capsule, const Color& color, bool bDepthTest = true, bool bSolid = false ) { AddCapsule( capsule, Quat::V_Identity, color, bDepthTest, bSolid ); }

	// Note: Its caps, its outline and, fainter, four lines along its side that turn with the rotation
	void AddCylinder( const Cylinder& cylinder, const Quat& rotation, const Color& color, bool bDepthTest = true, bool bSolid = false );

	void AddConvexHull( const ConvexHull& hull, const Matrix44& transform, const Color& color, bool bDepthTest = true, bool bSolid = false );

	// Note: The twelve edges between its corners
	void AddFrustum( const Frustum& frustum, const Color& color, bool bDepthTest = true );

	// Note: From its origin, with an arrowhead at the end
	void AddRay( const Ray& ray, float length, const Color& color, bool bDepthTest = true );

	// Note: A square around the point of the plane that is nearest to center, with the normal in its middle. Its sides go on as fading dashes, as
	// the plane has no end
	void AddPlane( const Plane& plane, const Vec3& center, float size, const Color& color, bool bDepthTest = true );

	const std::vector<Line>&     GetLines( bool bDepthTest ) const { return bDepthTest ? m_DepthTestedLines : m_OverlayLines; }
	const std::vector<Triangle>& GetTriangles( bool bDepthTest ) const { return bDepthTest ? m_DepthTestedTriangles : m_OverlayTriangles; }
	void                         Clear();

	// Note: Adds the lines of the outlines, which depend on the camera. Render calls it
	void AddOutlines( const Matrix44& viewProjection );

	// Note: Needs the OpenGL context, and a framebuffer with the depth of the scene. Without a shader it draws nothing, but still forgets the shapes
	void Render( const Matrix44& viewProjection, const Shader* shader );

	void Destroy();

private:
	// A shape whose outline depends on the camera. A sphere is a capsule with both ends together, and a cylinder only has its sides
	struct Outline
	{
		Capsule capsule;
		Color   color;
		bool    bDepthTest;
		bool    bRoundEnds = true;
	};

	void DrawLines( const std::vector<Line>& lines ) const;
	void DrawTriangles( const std::vector<Triangle>& triangles ) const;

	std::vector<Line>     m_DepthTestedLines;
	std::vector<Line>     m_OverlayLines;
	std::vector<Triangle> m_DepthTestedTriangles;
	std::vector<Triangle> m_OverlayTriangles;
	std::vector<Outline>  m_Outlines;

	u32 m_VertexArray  = 0;
	u32 m_VertexBuffer = 0;
};

// Draws debug shapes for one frame from any code. Does nothing without an editor
namespace debugDraw
{
// Note: The editor sets its own while it is open. Null draws nothing
void SetTarget( EditorDebugDraw* target );

void DrawLine( const Vec3& from, const Vec3& to, const Color& color, bool bDepthTest = true );
void DrawTriangle( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, bool bDepthTest = true );

void DrawBox( const BoundingBox& box, const Matrix44& transform, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawAxisAlignedBox( const AxisAlignedBox& box, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawOrientedBox( const OrientedBox& box, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawSphere( const Sphere& sphere, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawSphere( const Sphere& sphere, const Quat& rotation, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawCapsule( const Capsule& capsule, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawCapsule( const Capsule& capsule, const Quat& rotation, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawCylinder( const Cylinder& cylinder, const Quat& rotation, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawConvexHull( const ConvexHull& hull, const Matrix44& transform, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawFrustum( const Frustum& frustum, const Color& color, bool bDepthTest = true );
void DrawRay( const Ray& ray, float length, const Color& color, bool bDepthTest = true );
void DrawPlane( const Plane& plane, const Vec3& center, float size, const Color& color, bool bDepthTest = true );
} // namespace debugDraw
