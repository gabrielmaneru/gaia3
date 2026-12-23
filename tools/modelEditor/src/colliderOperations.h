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

// What the Collider tab does to one shape. A hull is built again from its corners each time, so it is always convex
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
// Nothing else of a model can stick out of a collider. Only of what is behind all the planes, with its faces cut there.
// Empty for a flat model
std::vector<Vec3> GetModelPoints( const ModelSource& source, const std::vector<std::string>& meshes, const std::vector<Plane>& planes = {} );

// Note: The hull with the settings' corners, fitted and then cut, also by its planes. Empty for a flat model
ConvexHull Generate( const std::vector<Vec3>& points, const ColliderSettings& settings );

FarthestPoint FindFarthestPoint( const ConvexHull& hull, const std::vector<Vec3>& points );

// Note: Out of all the shapes, as what is out of one can be inside another
FarthestPoint FindFarthestPoint( const ColliderData& data, const std::vector<Vec3>& points );

// Note: A box, a capsule or another solid around its hull, or a hull again from the model. False, changing nothing, when there is no
// solid to make it from
bool SetType( ColliderShape& shape, ColliderType type, const ModelSource& source );

// Note: What is behind the plane, with a flat face on it. Empty when nothing is
ConvexHull Cut( const ConvexHull& hull, const Plane& plane );

// Note: Each half is made again from the part of the model on its side, so it is closer to it than half of the shape. False
// when one of them has nothing solid
bool CutInTwo( const ColliderShape& shape, const ModelSource& source, const Plane& plane, ColliderShape& outBehind, ColliderShape& outFront );

// Note: One added or moved is pinned. False, changing nothing, when the point is inside or there is no room for more
bool AddCorner( ColliderShape& shape, const Vec3& point );

// Note: One moved inside is gone. False, changing nothing, when no solid is left
bool MoveCorner( ColliderShape& shape, const Vec3& corner, const Vec3& position );
bool DeleteCorner( ColliderShape& shape, const Vec3& corner );

bool HasCorner( const ConvexHull& hull, const Vec3& corner );
bool IsPinned( const ColliderShape& shape, const Vec3& corner );
void SetPinned( ColliderShape& shape, const Vec3& corner, bool bPinned );

// Note: With its pinned corners and planes, and each cut on the side it goes to
void Transform( ColliderShape& shape, const Matrix44& matrix );
} // namespace ColliderOperations
