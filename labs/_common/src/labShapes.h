#pragma once

#include <core/math/geometry/raycast.h>
#include <core/math/matrix.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/capsule.h>
#include <core/math/shapes/convexHull.h>
#include <core/math/shapes/cylinder.h>
#include <core/math/shapes/frustum.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/plane.h>
#include <core/math/shapes/ray.h>
#include <core/math/shapes/segment.h>
#include <core/math/shapes/sphere.h>
#include <core/math/shapes/triangle.h>
#include <core/system/types.h>
#include <core/utils/color.h>

enum class LabShape : u8
{
	Segment,
	Ray,
	Plane,
	Sphere,
	AxisAlignedBox,
	OrientedBox,
	Capsule,
	Triangle,
	Frustum,
	Cylinder,
	Hull,
	Count
};

const char* GetLabShapeName( LabShape shape );

// Note: Each shape is about one unit in size around the origin, and is then transformed by matrix
Segment        MakeLabSegment( const Matrix44& matrix );
Ray            MakeLabRay( const Matrix44& matrix );
Plane          MakeLabPlane( const Matrix44& matrix );
Sphere         MakeLabSphere( const Matrix44& matrix );
AxisAlignedBox MakeLabAxisAlignedBox( const Matrix44& matrix );
OrientedBox    MakeLabOrientedBox( const Matrix44& matrix );
Capsule        MakeLabCapsule( const Matrix44& matrix );
Triangle       MakeLabTriangle( const Matrix44& matrix );
Frustum        MakeLabFrustum( const Matrix44& matrix );
ConvexHull     MakeLabConvexHull( const Matrix44& matrix );

// Note: Only follows the position and rotation of matrix, as a cylinder can't be stretched
Cylinder MakeLabCylinder( const Matrix44& matrix );

// Note: The alpha that fills the shapes, so what is behind or inside them can be seen
constexpr float kLabFillAlpha = 0.12f;

// Note: Its lines and, when it is closed, a see-through fill
void DrawLabShape( LabShape shape, const Matrix44& matrix, const Color& color, float fillAlpha = kLabFillAlpha );

// Note: The solid shape a bit smaller, with light from above. The axis aligned box is drawn before it grows to hold its turned one. Shapes that
// aren't solid draw nothing
void DrawLitLabShape( LabShape shape, const Matrix44& matrix, const Color& color );

// Note: Centered on the point of the screen where position is
void DrawLabText( const Vec3& position, const char* text, const Color& color );

// Note: To select shapes with a click. A plane is only hit inside the square that is drawn, and segments, rays, frustums and hulls are never
// hit
bool RaycastLabShape( LabShape shape, const Matrix44& matrix, const Ray& ray, RayHit& outHit );

// Note: A small sphere to mark a point
void DrawLabPoint( const Vec3& point, const Color& color );
