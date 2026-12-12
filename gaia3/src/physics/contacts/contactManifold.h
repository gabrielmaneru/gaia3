#pragma once

#include <core/types.h>
#include <math/vector.h>

#include <vector>

struct ContactPoint
{
	// Note: In the world, halfway between the two surfaces
	Vec3 position = Vec3::V_Zero;

	// Note: How far the shapes overlap there, along the normal
	float depth = 0.0f;

	// Note: Which faces, edges or triangles made it, the same a step later while they still touch there
	u64 feature = 0;
};

// Where two shapes touch, up to four points with the same normal
struct ContactManifold
{
	static constexpr u32 kMaxPoints = 4;

	// Note: The cosine of a few degrees, normals this near count as the same
	static constexpr float kSameNormalCos = 0.999f;

	// Note: From the first shape to the second, unit length. Moving the second along it parts them
	Vec3         normal = Vec3::V_Up;
	ContactPoint points[kMaxPoints];
	u32          pointCount = 0;

	// Note: From a point on each surface
	void AddPoint( const Vec3& onFirst, const Vec3& onSecond, u64 feature );

	// Note: Keeps a deep one and the ones that spread the widest from it when there are more than fit
	void SetPoints( const std::vector<ContactPoint>& candidates );

	// Note: As if the shapes came in the other order
	void Flip() { normal = -normal; }

	// Note: Its deepest point's, 0 without any
	float GetDepth() const;
};
