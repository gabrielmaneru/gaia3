#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/shapes/plane.h>
#include <core/math/topology/halfEdgeMesh.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

// The smallest convex solid around some points. With a limit of corners, it is close to it
class ConvexHull
{
public:
	static constexpr u32 kNoLimit = ~0u;

	ConvexHull() = default;

	// Note: Empty when all the points are on a plane. Each step adds the point that sticks out the most, so a limit only leaves out the least
	// important ones. The first pinnedCount points go before the others
	explicit ConvexHull( const std::vector<Vec3>& points, u32 maxCorners = kNoLimit, u32 pinnedCount = 0 );

	// Note: For a hull that is already made, like one from a file. Empty when the faces don't make a closed convex solid
	static ConvexHull FromFaces( std::vector<Vec3> corners, const std::vector<std::vector<u32>>& faces );

	bool IsEmpty() const { return m_Mesh.IsEmpty(); }

	const HalfEdgeMesh&      GetMesh() const { return m_Mesh; }
	const std::vector<Vec3>& GetCorners() const { return m_Mesh.GetCorners(); }

	// Note: One for each face, pointing out. No corner of the face is in front of it
	const std::vector<Plane>& GetPlanes() const { return m_Planes; }

	BoundingBox GetBounds() const;
	float       GetVolume() const;

	// Note: The distance to the plane of the face that the point is farthest out of. Negative inside
	float GetSignedDistance( const Vec3& point ) const;

	// Note: A matrix that mirrors also flips the faces, so they still point out
	ConvexHull Transformed( const Matrix44& matrix ) const;

private:
	bool Build( std::vector<Vec3> corners, const std::vector<std::vector<u32>>& faces );

	HalfEdgeMesh       m_Mesh;
	std::vector<Plane> m_Planes;
};
