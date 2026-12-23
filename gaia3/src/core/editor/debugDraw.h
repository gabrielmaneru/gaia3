#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/quaternion.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/capsule.h>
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
	void AddAxisAlignedBox( const AxisAlignedBox& box, const Color& color, bool bDepthTest = true, bool bSolid = false );
	void AddOrientedBox( const OrientedBox& box, const Color& color, bool bDepthTest = true, bool bSolid = false );

	// Note: Its outline from the camera and, fainter, a circle round each of its axes, which show it turning
	void AddSphere( const Sphere& sphere, const Quat& rotation, const Color& color, bool bDepthTest = true );
	void AddSphere( const Sphere& sphere, const Color& color, bool bDepthTest = true ) { AddSphere( sphere, Quat::V_Identity, color, bDepthTest ); }

	// Note: Its outline from the camera and, fainter, a circle at each end, the four lines between them and the half circles
	// over each end. The rotation only turns them round its segment
	void AddCapsule( const Capsule& capsule, const Quat& rotation, const Color& color, bool bDepthTest = true );
	void AddCapsule( const Capsule& capsule, const Color& color, bool bDepthTest = true ) { AddCapsule( capsule, Quat::V_Identity, color, bDepthTest ); }

	// Note: Its caps, its outline from the camera along its side and, fainter, four lines along its side that turn with the rotation
	void AddCylinder( const Cylinder& cylinder, const Quat& rotation, const Color& color, bool bDepthTest = true );

	// Note: The twelve edges between its corners
	void AddFrustum( const Frustum& frustum, const Color& color, bool bDepthTest = true );

	// Note: From the origin for length, with an arrowhead
	void AddRay( const Ray& ray, float length, const Color& color, bool bDepthTest = true );

	// Note: A square of size around the point of the plane nearest center, with its normal from the middle
	void AddPlane( const Plane& plane, const Vec3& center, float size, const Color& color, bool bDepthTest = true );

	const std::vector<Line>&     GetLines( bool bDepthTest ) const { return bDepthTest ? m_DepthTestedLines : m_OverlayLines; }
	const std::vector<Triangle>& GetTriangles( bool bDepthTest ) const { return bDepthTest ? m_DepthTestedTriangles : m_OverlayTriangles; }
	void                         Clear();

	// Note: The lines of the outlines that wait for the camera. Render does it
	void AddOutlines( const Matrix44& viewProjection );

	// Note: Needs the OpenGL context, the bound framebuffer holds the scene's depth. Without a shader nothing is drawn, and it is forgotten
	void Render( const Matrix44& viewProjection, const Shader* shader );

	void Destroy();

private:
	// What is seen edge-on from the camera. A sphere is a capsule with its ends together, and a cylinder only has its sides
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

// Draws debug shapes from anywhere for one frame, nothing without an editor
namespace debugDraw
{
// Note: Where the shapes go, null for nowhere. The editor sets its own while it is open
void SetTarget( EditorDebugDraw* target );

void DrawLine( const Vec3& from, const Vec3& to, const Color& color, bool bDepthTest = true );
void DrawTriangle( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color, bool bDepthTest = true );

void DrawBox( const BoundingBox& box, const Matrix44& transform, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawAxisAlignedBox( const AxisAlignedBox& box, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawOrientedBox( const OrientedBox& box, const Color& color, bool bDepthTest = true, bool bSolid = false );
void DrawSphere( const Sphere& sphere, const Color& color, bool bDepthTest = true );
void DrawSphere( const Sphere& sphere, const Quat& rotation, const Color& color, bool bDepthTest = true );
void DrawCapsule( const Capsule& capsule, const Color& color, bool bDepthTest = true );
void DrawCapsule( const Capsule& capsule, const Quat& rotation, const Color& color, bool bDepthTest = true );
void DrawCylinder( const Cylinder& cylinder, const Quat& rotation, const Color& color, bool bDepthTest = true );
void DrawFrustum( const Frustum& frustum, const Color& color, bool bDepthTest = true );
void DrawRay( const Ray& ray, float length, const Color& color, bool bDepthTest = true );
void DrawPlane( const Plane& plane, const Vec3& center, float size, const Color& color, bool bDepthTest = true );
} // namespace debugDraw
