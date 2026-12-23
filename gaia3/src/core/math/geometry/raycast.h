#pragma once

#include <core/math/matrix.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/capsule.h>
#include <core/math/shapes/cylinder.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/plane.h>
#include <core/math/shapes/ray.h>
#include <core/math/shapes/sphere.h>
#include <core/math/shapes/triangle.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

// Note: Where a ray first meets a shape. The normal is unit length and faces back toward the ray's origin
struct RayHit
{
	float distance = 0.0f;
	Vec3  point;
	Vec3  normal;
};

// Note: The first point along the ray on the shape, false when it misses. A ray starting inside a solid shape hits
// at its origin, with the normal back along the ray. A plane and a triangle are hit from either side
bool Raycast( const Ray& ray, const Plane& plane, RayHit& outHit );
bool Raycast( const Ray& ray, const Sphere& sphere, RayHit& outHit );

// Note: Slabs, the ray is inside each pair of opposite faces between the times it crosses them
bool Raycast( const Ray& ray, const AxisAlignedBox& box, RayHit& outHit );
bool Raycast( const Ray& ray, const OrientedBox& box, RayHit& outHit );

// Note: The nearest hit of its side and of the spheres at its ends
bool Raycast( const Ray& ray, const Capsule& capsule, RayHit& outHit );

// Note: Its side or the cap that faces the ray
bool Raycast( const Ray& ray, const Cylinder& cylinder, RayHit& outHit );

// Note: Möller–Trumbore, edges and corners included. A triangle with no area is never hit
bool Raycast( const Ray& ray, const Triangle& triangle, RayHit& outHit );

// Note: The nearest of a mesh's triangles, three indices each into positions, like ModelDrawData's. outTriangle is the
// hit one's number, its indices start at 3 times it. Tests every triangle
bool Raycast( const Ray& ray, const std::vector<Vec3>& positions, const std::vector<u32>& indices, RayHit& outHit, u32& outTriangle );

// Note: From the near plane through a pixel, counted from the top left of a target of size pixels. False for a
// projection that flattens space or an empty target
bool MakeScreenRay( const Matrix44& viewProjection, const Vec2& pixel, const Vec2& size, Ray& outRay );
