#pragma once

#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

// Note: The squared distance from point to the segment between a and b
float GetDistanceToSegmentSq( const Vec2& point, const Vec2& a, const Vec2& b );
float GetDistanceToSegmentSq( const Vec3& point, const Vec3& a, const Vec3& b );

// Note: The weights of a, b and c that give point. Some are negative when the point is outside the triangle. Returns false for a triangle
// without area
bool GetBarycentric( const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& point, Vec3& outWeights );

// Note: Newell's method, which also works when the polygon isn't exactly flat. Zero for a polygon without area
Vec3 GetPolygonNormal( const std::vector<Vec3>& points );

// Note: The angle at corner, in radians, between the sides to previous and to next
float GetCornerAngle( const Vec3& previous, const Vec3& corner, const Vec3& next );

// Note: Zero when there are no points
Vec3 GetCentroid( const std::vector<Vec3>& points );

// Note: Whether every corner turns the same way around normal. Straight corners are allowed
bool IsConvexPolygon( const std::vector<Vec3>& points, const Vec3& normal );

// Note: The s and t for which origin + edge1 * s + edge2 * t is the point on their plane. Returns false when the edges are parallel
bool GetPlanarCoordinates( const Vec3& origin, const Vec3& edge1, const Vec3& edge2, const Vec3& point, Vec2& outCoordinates );
