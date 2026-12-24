#pragma once

#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

struct RigidTransform;

// What the normal of a contact comes from
enum class AxisSource : u8
{
	FirstFace,
	SecondFace,
	Edges
};

// Which part of each collider made a contact point, to find the same point in the next step. Each collider type gives its own meaning to
// the numbers, and the rest only compares them
struct ContactFeature
{
	// Note: For a point that isn't on a numbered part, like the middle of a face
	static constexpr u32 kWhole = ~0u;

	u32 first  = kWhole;
	u32 second = kWhole;

	// Note: The index of each collider's shape, 0 when it isn't a compound
	u32 firstShape  = 0;
	u32 secondShape = 0;

	bool operator==( const ContactFeature& rhs ) const = default;

	// Note: Sorts by the first collider's shape and feature, then by the second's
	bool operator<( const ContactFeature& rhs ) const;
};

struct ContactPoint
{
	// Note: Halfway between the two surfaces
	Vec3 position = Vec3::V_Zero;

	// Note: How far the shapes overlap at this point, along the normal
	float depth = 0.0f;

	// Note: Stays the same between steps while the same parts touch
	ContactFeature feature;
};

// Where two shapes touch: up to four points with the same normal, in the space of the first collider
struct ContactManifold
{
	static constexpr u32 kMaxPoints = 4;

	// Note: The cosine of about 2.5 degrees. Normals closer than this count as the same
	static constexpr float kSameNormalCos = 0.999f;

	// Note: Shapes this close already have a contact, whose negative depth is the gap. So bodies that were pushed apart keep it
	static constexpr float kMargin = 0.01f;

	// Note: From the first shape to the second, with length 1. Moving the second shape along it separates them
	Vec3         normal = Vec3::V_Up;
	ContactPoint points[kMaxPoints];
	u32          pointCount = 0;

	// Note: Takes the point on each surface
	void AddPoint( const Vec3& onFirst, const Vec3& onSecond, const ContactFeature& feature );

	// Note: Keeps up to four of the candidates. Points that touch go first, as they hold the bodies: a deep one and the ones farthest around
	// it. The closest of the points still apart fill the remaining places
	void SetPoints( const std::vector<ContactPoint>& candidates );

	// Note: The same contact with the two shapes swapped
	void Flip();

	ContactManifold Transformed( const RigidTransform& transform ) const;

	// Note: The depth of the deepest point. It is negative when the shapes are apart, and 0 without points
	float GetDepth() const;

	// Note: Whether any point touches or overlaps
	bool IsTouching() const { return pointCount > 0 && GetDepth() >= 0.0f; }

	// Note: Drawn over everything. Each point has the overlap in red and an arrow along the normal, fainter when the shapes are still apart
	void Editor_DebugDraw() const;

private:
	void SetSpreadPoints( const std::vector<ContactPoint>& candidates );
};

// Note: Merges the manifolds with the same normal, without repeating points. A manifold that isn't in bCounted only adds its points to
// another one
void AddMergedManifolds( const std::vector<ContactManifold>& manifolds, const std::vector<bool>& bCounted, std::vector<ContactManifold>& outManifolds );
