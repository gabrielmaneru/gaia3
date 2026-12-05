#pragma once

#include <core/types.h>
#include <math/matrix.h>
#include <math/vector.h>

#include <vector>

// Note: The squared distance from point to the segment from a to b
float GetDistanceToSegmentSq( const Vec2& point, const Vec2& a, const Vec2& b );
float GetDistanceToSegmentSq( const Vec3& point, const Vec3& a, const Vec3& b );

// Note: The weights of a, b and c that give point, false for a triangle with no area. Some weight is negative for a
// point outside the triangle
bool GetBarycentric( const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& point, Vec3& outWeights );

// Note: Newell's method, sensible even for a polygon that isn't quite flat, zero for one with no area
Vec3 GetPolygonNormal( const std::vector<Vec3>& points );

// Note: In radians, between the sides from corner to previous and to next
float GetCornerAngle( const Vec3& previous, const Vec3& corner, const Vec3& next );

// Note: Zero for no points
Vec3 GetCentroid( const std::vector<Vec3>& points );

// Note: Every corner turning the same way round normal, a straight corner counts
bool IsConvexPolygon( const std::vector<Vec3>& points, const Vec3& normal );

// Note: s and t with origin + edge1 * s + edge2 * t the point's place on their plane, false when the edges are in line
bool GetPlanarCoordinates( const Vec3& origin, const Vec3& edge1, const Vec3& edge2, const Vec3& point, Vec2& outCoordinates );

// Note: The inverse transpose of the linear part, which turns normals, false for a matrix that flattens
bool GetNormalMatrix( const Matrix44& matrix, Matrix33& outNormalMatrix );

// Note: Two unit axes at right angles to axis and to each other, so x, axis and z make a right-handed basis
void GetPerpendicularAxes( const Vec3& axis, Vec3& outX, Vec3& outZ );
