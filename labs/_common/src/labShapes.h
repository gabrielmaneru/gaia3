#pragma once

#include <core/types.h>
#include <gfx/color.h>
#include <math/geometry/raycast.h>
#include <math/matrix.h>
#include <math/shapes/axisAlignedBox.h>
#include <math/shapes/capsule.h>
#include <math/shapes/frustum.h>
#include <math/shapes/orientedBox.h>
#include <math/shapes/plane.h>
#include <math/shapes/ray.h>
#include <math/shapes/segment.h>
#include <math/shapes/sphere.h>
#include <math/shapes/triangle.h>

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
	Count
};

const char* GetLabShapeName( LabShape shape );

// Note: Each shape about a unit in size around the origin, moved by matrix
Segment        MakeLabSegment( const Matrix44& matrix );
Ray            MakeLabRay( const Matrix44& matrix );
Plane          MakeLabPlane( const Matrix44& matrix );
Sphere         MakeLabSphere( const Matrix44& matrix );
AxisAlignedBox MakeLabAxisAlignedBox( const Matrix44& matrix );
OrientedBox    MakeLabOrientedBox( const Matrix44& matrix );
Capsule        MakeLabCapsule( const Matrix44& matrix );
Triangle       MakeLabTriangle( const Matrix44& matrix );
Frustum        MakeLabFrustum( const Matrix44& matrix );

void DrawLabShape( LabShape shape, const Matrix44& matrix, const Color& color );

// Note: For picking. A plane only counts within its drawn square, and segments, rays and frustums are never hit
bool RaycastLabShape( LabShape shape, const Matrix44& matrix, const Ray& ray, RayHit& outHit );

// Note: A small sphere marking a point, like a closest point
void DrawLabPoint( const Vec3& point, const Color& color );
