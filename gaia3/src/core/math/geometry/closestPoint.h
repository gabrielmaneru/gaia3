#pragma once

#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/capsule.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/plane.h>
#include <core/math/shapes/segment.h>
#include <core/math/shapes/sphere.h>
#include <core/math/shapes/triangle.h>
#include <core/math/vector.h>

// Note: The point of each shape that is nearest to point. A point inside a solid shape is its own closest point. Planes and triangles are
// only a surface
Vec3 GetClosestPoint( const Segment& segment, const Vec3& point );
Vec3 GetClosestPoint( const Plane& plane, const Vec3& point );
Vec3 GetClosestPoint( const Sphere& sphere, const Vec3& point );
Vec3 GetClosestPoint( const AxisAlignedBox& box, const Vec3& point );
Vec3 GetClosestPoint( const OrientedBox& box, const Vec3& point );
Vec3 GetClosestPoint( const Capsule& capsule, const Vec3& point );
Vec3 GetClosestPoint( const Triangle& triangle, const Vec3& point );

// Note: The nearest pair of points, one on each. Parallel segments have many such pairs, and it gives one of them
void GetClosestPoints( const Segment& first, const Segment& second, Vec3& outOnFirst, Vec3& outOnSecond );

// Note: When the segment goes through the triangle, both are the point where it crosses
void GetClosestPoints( const Segment& segment, const Triangle& triangle, Vec3& outOnSegment, Vec3& outOnTriangle );

// Note: When the segment goes through the box, both are its first point inside
void GetClosestPoints( const Segment& segment, const AxisAlignedBox& box, Vec3& outOnSegment, Vec3& outOnBox );
void GetClosestPoints( const Segment& segment, const OrientedBox& box, Vec3& outOnSegment, Vec3& outOnBox );
