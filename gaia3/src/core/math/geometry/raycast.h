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

// Where a ray first meets a shape. The normal has length 1 and points to the side the ray came from
struct RayHit
{
	float distance = 0.0f;
	Vec3  point;
	Vec3  normal;
};

// Note: The first point of the shape along the ray. Returns false when there is none. A ray that starts inside a solid shape hits at its
// origin, and the normal is opposite to the ray. Planes and triangles are hit from both sides
bool Raycast( const Ray& ray, const Plane& plane, RayHit& outHit );
bool Raycast( const Ray& ray, const Sphere& sphere, RayHit& outHit );

// Note: The slab method: between two opposite faces, the ray is inside from the time it crosses one to the time it crosses the other
bool Raycast( const Ray& ray, const AxisAlignedBox& box, RayHit& outHit );
bool Raycast( const Ray& ray, const OrientedBox& box, RayHit& outHit );

// Note: The nearest hit between its side and the spheres at its ends
bool Raycast( const Ray& ray, const Capsule& capsule, RayHit& outHit );

// Note: Hits its side or one of its caps
bool Raycast( const Ray& ray, const Cylinder& cylinder, RayHit& outHit );

// Note: The Möller-Trumbore method, which counts edges and corners. A triangle without area is never hit
bool Raycast( const Ray& ray, const Triangle& triangle, RayHit& outHit );

// Note: The nearest hit with a mesh. Each triangle is three indices into positions, like in ModelDrawData. outTriangle is the index of the
// triangle, so its indices start at outTriangle * 3. It tests every triangle
bool Raycast( const Ray& ray, const std::vector<Vec3>& positions, const std::vector<u32>& indices, RayHit& outHit, u32& outTriangle );

// Note: A ray from the near plane through a pixel, counted from the top left of a target of that size. Returns false for an empty target
// or a projection without an inverse
bool MakeScreenRay( const Matrix44& viewProjection, const Vec2& pixel, const Vec2& size, Ray& outRay );
