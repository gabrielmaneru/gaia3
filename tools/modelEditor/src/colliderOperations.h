#pragma once

#include <core/types.h>
#include <gfx/model/modelAsset.h>
#include <math/matrix.h>
#include <math/shapes/convexHull.h>
#include <math/shapes/plane.h>
#include <math/vector.h>
#include <physics/colliderAsset.h>

#include <string>
#include <vector>

// What the Collider tab does to one convex piece. It is built again from its corners each time, so it is always convex
namespace ColliderOperations
{
constexpr u32 kMinCorners = 4;
constexpr u32 kMaxCorners = 64;

// The point of a model farthest out of its collider
struct FarthestPoint
{
	Vec3 point = Vec3::V_Zero;

	// Note: 0 when they are all inside
	float distance = 0.0f;
};

// Note: The corners of the hull around the meshes of those names, or around them all without any, in the model's space.
// Nothing else of a model can stick out of a collider. Empty for a flat model
std::vector<Vec3> GetModelPoints( const ModelAsset& asset, const std::vector<std::string>& meshes );

// Note: The hull with the settings' corners, fitted and then cut. Empty for a flat model
ConvexHull Generate( const std::vector<Vec3>& points, const ColliderSettings& settings );

FarthestPoint FindFarthestPoint( const ConvexHull& hull, const std::vector<Vec3>& points );

// Note: What is behind the plane, with a flat face on it. Empty when nothing is
ConvexHull Cut( const ConvexHull& hull, const Plane& plane );

// Note: One added or moved is pinned. False, changing nothing, when the point is inside or there is no room for more
bool AddCorner( ColliderPiece& piece, const Vec3& point );

// Note: One moved inside is gone. False, changing nothing, when no solid is left
bool MoveCorner( ColliderPiece& piece, const Vec3& corner, const Vec3& position );
bool DeleteCorner( ColliderPiece& piece, const Vec3& corner );

bool HasCorner( const ConvexHull& hull, const Vec3& corner );
bool IsPinned( const ColliderPiece& piece, const Vec3& corner );
void SetPinned( ColliderPiece& piece, const Vec3& corner, bool bPinned );

// Note: With its pinned corners, and each cut on the side it goes to
void Transform( ColliderPiece& piece, const Matrix44& matrix );
} // namespace ColliderOperations
