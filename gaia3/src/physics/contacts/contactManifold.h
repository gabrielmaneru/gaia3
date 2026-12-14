#pragma once

#include <core/types.h>
#include <math/vector.h>

#include <vector>

// What gave the normal of a contact
enum class AxisSource : u8
{
	FirstFace,
	SecondFace,
	Edges
};

// Note: Where a hull's piece and a mesh's triangle go in a feature, after what MakeContactFeature puts
constexpr u32 kPieceFeatureShift = 34;
constexpr u32 kMeshFeatureShift  = 42;

// Note: What made a contact point, to find it again a step later. Past 256 faces or sides numbers repeat, which at worst
// starts a point from another's impulse
constexpr u64 MakeContactFeature( AxisSource source, u32 first, u32 second, u32 sideBefore = 0, u32 sideAfter = 0 )
{
	return static_cast<u64>( source ) | static_cast<u64>( first & 0xff ) << 2 | static_cast<u64>( second & 0xff ) << 10 | static_cast<u64>( sideBefore & 0xff ) << 18 | static_cast<u64>( sideAfter & 0xff ) << 26;
}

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
