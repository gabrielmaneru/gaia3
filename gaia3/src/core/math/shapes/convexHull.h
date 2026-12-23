#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/shapes/plane.h>
#include <core/math/topology/halfEdgeMesh.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

// The smallest convex solid around some points, or close to it when its corners are limited
class ConvexHull
{
public:
	static constexpr u32 kNoLimit = ~0u;

	ConvexHull() = default;

	// Note: Empty when the points are all on one plane. Each corner added is the point that sticks out the most, so a limit
	// leaves out the ones that matter least. The first pinnedCount points go before the others
	explicit ConvexHull( const std::vector<Vec3>& points, u32 maxCorners = kNoLimit, u32 pinnedCount = 0 );

	// Note: One already made, like from a file. Empty when the faces don't close a convex solid
	static ConvexHull FromFaces( std::vector<Vec3> corners, const std::vector<std::vector<u32>>& faces );

	bool IsEmpty() const { return m_Mesh.IsEmpty(); }

	const HalfEdgeMesh&      GetMesh() const { return m_Mesh; }
	const std::vector<Vec3>& GetCorners() const { return m_Mesh.GetCorners(); }

	// Note: One per face, facing out, with none of the face's corners in front
	const std::vector<Plane>& GetPlanes() const { return m_Planes; }

	BoundingBox GetBounds() const;
	float       GetVolume() const;

	// Note: To the plane of the face it is farthest out of, negative inside
	float GetSignedDistance( const Vec3& point ) const;

	// Note: A mirroring matrix also turns the faces around, so they keep facing out
	ConvexHull Transformed( const Matrix44& matrix ) const;

private:
	bool Build( std::vector<Vec3> corners, const std::vector<std::vector<u32>>& faces );

	HalfEdgeMesh       m_Mesh;
	std::vector<Plane> m_Planes;
};
