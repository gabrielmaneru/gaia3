#pragma once

#include <core/math/geometry/raycast.h>
#include <core/math/matrix.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/capsule.h>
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
