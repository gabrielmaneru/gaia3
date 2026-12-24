#pragma once

#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/triangle.h>
#include <core/math/topology/box.h>
#include <core/math/vector.h>
#include <core/physics/shapes/shapeFace.h>
#include <core/system/types.h>

// A shape with flat faces and straight edges, so that SAT works the same with boxes and triangles
struct Polytope
{
	struct Face
	{
		// Note: The corners go counterclockwise seen from outside
		Vec3 normal      = Vec3::V_Up;
		u32  corners[4]  = {};
		u32  cornerCount = 0;
	};

	struct Edge
	{
		u32 from      = 0;
		u32 to        = 0;
		u32 direction = 0;
	};

	explicit Polytope( const OrientedBox& box );

	// Note: Only has a front face, so nothing touches it from behind
	explicit Polytope( const Triangle& triangle );

	Vec3 vertices[BoxTopology::kVertexCount];
	u32  vertexCount = 0;
	Face faces[BoxTopology::kFaceCount];
	u32  faceCount = 0;
	Edge edges[BoxTopology::kEdgeCount];
	u32  edgeCount = 0;

	// Note: The directions of its edges, one for each group of parallel edges
	Vec3 directions[3];
	u32  directionCount = 0;

	bool bOneSided = false;

	// Note: After the last corner comes the first one again
	const Vec3& GetCorner( const Face& face, u32 corner ) const { return vertices[face.corners[corner % face.cornerCount]]; }

	// Note: The index of the face that looks the most toward direction
	u32 GetFaceToward( const Vec3& direction ) const;

	// Note: The feature of a corner is its index, the same as in its collider. The edges come after the corners
	u32 GetEdgeFeature( u32 edge ) const { return vertexCount + edge; }

	// Note: How far the shape goes along direction, measured from the origin
	float GetReach( const Vec3& direction ) const;
};

ShapeFace MakeShapeFace( const Polytope& polytope, u32 face );
