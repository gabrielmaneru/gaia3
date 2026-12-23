#pragma once

#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/triangle.h>
#include <core/math/topology/box.h>
#include <core/math/vector.h>
#include <core/physics/shapes/shapeFace.h>
#include <core/system/types.h>

// A shape of flat faces and straight edges, so SAT treats a box and a triangle the same
struct Polytope
{
	struct Face
	{
		// Note: The corners turn counterclockwise seen from outside, each one with the next makes a side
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

	// Note: Only has its front, so nothing touches it from behind
	explicit Polytope( const Triangle& triangle );

	Vec3 vertices[BoxTopology::kVertexCount];
	u32  vertexCount = 0;
	Face faces[BoxTopology::kFaceCount];
	u32  faceCount = 0;
	Edge edges[BoxTopology::kEdgeCount];
	u32  edgeCount = 0;

	// Note: Of its edges, parallel ones share one
	Vec3 directions[3];
	u32  directionCount = 0;

	bool bOneSided = false;

	// Note: Past the last corner is the first again
	const Vec3& GetCorner( const Face& face, u32 corner ) const { return vertices[face.corners[corner % face.cornerCount]]; }

	// Note: The one that faces direction the most
	u32 GetFaceToward( const Vec3& direction ) const;

	// Note: A corner's feature is its number, the same as in its collider, and the edges go after them
	u32 GetEdgeFeature( u32 edge ) const { return vertexCount + edge; }

	// Note: How far it reaches along direction, from the origin
	float GetReach( const Vec3& direction ) const;
};

ShapeFace MakeShapeFace( const Polytope& polytope, u32 face );
