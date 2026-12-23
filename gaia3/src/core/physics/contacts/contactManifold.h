#pragma once

#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

struct RigidTransform;

// What gave the normal of a contact
enum class AxisSource : u8
{
	FirstFace,
	SecondFace,
	Edges
};

// What made a contact point, to find it again a step later: the part of each collider that is there. Only the type of each one
// knows what its own means, the rest just checks whether they are the same
struct ContactFeature
{
	// Note: Not a part that has a number, like the middle of a face
	static constexpr u32 kWhole = ~0u;

	u32 first  = kWhole;
	u32 second = kWhole;

	// Note: Which shape of each one, always 0 for one that isn't a compound
	u32 firstShape  = 0;
	u32 secondShape = 0;

	bool operator==( const ContactFeature& rhs ) const = default;

	// Note: By the first one's shape and part, and then by the second's
	bool operator<( const ContactFeature& rhs ) const;
};

struct ContactPoint
{
	// Note: Halfway between the two surfaces
	Vec3 position = Vec3::V_Zero;

	// Note: How far the shapes overlap there, along the normal
	float depth = 0.0f;

	// Note: The same a step later while they still touch there
	ContactFeature feature;
};

// Where two shapes touch, up to four points with the same normal, in the space of the first collider
struct ContactManifold
{
	static constexpr u32 kMaxPoints = 4;

	// Note: The cosine of a few degrees, normals this near count as the same
	static constexpr float kSameNormalCos = 0.999f;

	// Note: Bodies this near already have a contact, with the gap as a negative depth, so one pushed out keeps touching
	static constexpr float kMargin = 0.01f;

	// Note: From the first shape to the second, unit length. Moving the second along it parts them
	Vec3         normal = Vec3::V_Up;
	ContactPoint points[kMaxPoints];
	u32          pointCount = 0;

	// Note: From a point on each surface
	void AddPoint( const Vec3& onFirst, const Vec3& onSecond, const ContactFeature& feature );

	// Note: When there are more than fit, those that touch come first, as they hold the bodies, and the nearest of those still apart
	// fill what is left. A deep one and the ones that spread the widest from it when they don't all fit
	void SetPoints( const std::vector<ContactPoint>& candidates );

	// Note: As if the shapes came in the other order
	void Flip();

	ContactManifold Transformed( const RigidTransform& transform ) const;

	// Note: Its deepest point's, negative when they are still apart, 0 without any
	float GetDepth() const;

	// Note: Some point overlaps or just touches, not all are still apart
	bool IsTouching() const { return pointCount > 0 && GetDepth() >= 0.0f; }

	// Note: Over everything. At each point, the overlap in red from one surface to the other, and an arrow along the normal. Fainter
	// where they are still apart
	void Editor_DebugDraw() const;

private:
	void SetSpreadPoints( const std::vector<ContactPoint>& candidates );
};

// Note: Those that push the same way become one, with the points they share only once. One that doesn't count only gives its points
// to another
void AddMergedManifolds( const std::vector<ContactManifold>& manifolds, const std::vector<bool>& bCounted, std::vector<ContactManifold>& outManifolds );
