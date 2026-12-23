#pragma once

#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/capsule.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/plane.h>
#include <core/math/shapes/segment.h>
#include <core/math/shapes/sphere.h>
#include <core/math/shapes/triangle.h>
#include <core/math/vector.h>

// Note: The nearest point of each shape to point. Solid shapes give point itself when it is inside, a plane and a
// triangle are only their surface. Distances are the distance to the closest point
Vec3 GetClosestPoint( const Segment& segment, const Vec3& point );
Vec3 GetClosestPoint( const Plane& plane, const Vec3& point );
Vec3 GetClosestPoint( const Sphere& sphere, const Vec3& point );
Vec3 GetClosestPoint( const AxisAlignedBox& box, const Vec3& point );
Vec3 GetClosestPoint( const OrientedBox& box, const Vec3& point );
Vec3 GetClosestPoint( const Capsule& capsule, const Vec3& point );
Vec3 GetClosestPoint( const Triangle& triangle, const Vec3& point );

// Note: The pair of points, one on each, nearest each other. Parallel segments have many such pairs, this gives one
void GetClosestPoints( const Segment& first, const Segment& second, Vec3& outOnFirst, Vec3& outOnSecond );

// Note: A segment through the triangle gives the point where it crosses, on both
void GetClosestPoints( const Segment& segment, const Triangle& triangle, Vec3& outOnSegment, Vec3& outOnTriangle );

// Note: A segment through the box gives its first point inside the box, on both
void GetClosestPoints( const Segment& segment, const AxisAlignedBox& box, Vec3& outOnSegment, Vec3& outOnBox );
void GetClosestPoints( const Segment& segment, const OrientedBox& box, Vec3& outOnSegment, Vec3& outOnBox );
