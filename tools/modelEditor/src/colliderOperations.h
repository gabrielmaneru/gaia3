#pragma once

#include <core/math/matrix.h>
#include <core/math/shapes/convexHull.h>
#include <core/math/shapes/plane.h>
#include <core/math/vector.h>
#include <core/model/modelSource.h>
#include <core/physics/colliderData.h>
#include <core/system/types.h>

#include <string>
#include <vector>

// The edits that the Collider tab makes to one shape. Each edit makes the hull again from its corners, so it is always convex
namespace ColliderOperations
{
constexpr u32 kMinCorners = 4;
constexpr u32 kMaxCorners = 64;

// The point of a model that is farthest out of its collider
struct FarthestPoint
{
	Vec3 point = Vec3::V_Zero;

	// Note: 0 when every point is inside
	float distance = 0.0f;
};

// Note: The corners of the hull around the meshes with those names, or around the whole model when there are none, in the model's space. Only
// these corners can stick out of a collider. The planes cut the model first, and only what is behind all of them counts. Empty when the
// result is flat
std::vector<Vec3> GetModelPoints( const ModelSource& source, const std::vector<std::string>& meshes, const std::vector<Plane>& planes = {} );

// Note: Makes a hull with the number of corners in the settings, fits it to the model and applies the cuts and planes. Empty for a flat model
ConvexHull Generate( const std::vector<Vec3>& points, const ColliderSettings& settings );

FarthestPoint FindFarthestPoint( const ConvexHull& hull, const std::vector<Vec3>& points );

// Note: Compares with all the shapes, as a point out of one can be inside another
FarthestPoint FindFarthestPoint( const ColliderData& data, const std::vector<Vec3>& points );

// Note: Changes the shape to a solid around its hull, or to a hull made again from the model. Returns false, without changing anything, when
// the model isn't solid
bool SetType( ColliderShape& shape, ColliderType type, const ModelSource& source );

// Note: The part of the hull behind the plane, closed with a flat face. Empty when nothing is behind
ConvexHull Cut( const ConvexHull& hull, const Plane& plane );

// Note: Each half is made again from the part of the model on its side, so it fits better than half of the shape. Returns false when a half
// isn't solid
bool CutInTwo( const ColliderShape& shape, const ModelSource& source, const Plane& plane, ColliderShape& outBehind, ColliderShape& outFront );

// Note: The new corner is pinned. Returns false, without changing anything, when the point is inside or there are too many corners
bool AddCorner( ColliderShape& shape, const Vec3& point );

// Note: The corner is pinned, or disappears when it is moved inside. Returns false, without changing anything, when no solid is left
bool MoveCorner( ColliderShape& shape, const Vec3& corner, const Vec3& position );
bool DeleteCorner( ColliderShape& shape, const Vec3& corner );

bool HasCorner( const ConvexHull& hull, const Vec3& corner );
bool IsPinned( const ColliderShape& shape, const Vec3& corner );
void SetPinned( ColliderShape& shape, const Vec3& corner, bool bPinned );

// Note: Also transforms the pinned corners and the planes, and changes the side of each cut to the one it turns to
void Transform( ColliderShape& shape, const Matrix44& matrix );
} // namespace ColliderOperations
