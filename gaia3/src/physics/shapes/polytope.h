#pragma once

#include <core/types.h>
#include <math/shapes/orientedBox.h>
#include <math/shapes/segment.h>
#include <math/shapes/triangle.h>
#include <math/topology/box.h>
#include <math/vector.h>

#include <vector>

// A shape of flat faces and straight edges, so contacts treat a box, a triangle and the middle of a capsule the same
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

	// Note: No faces, and no edge either when its ends meet
	explicit Polytope( const Segment& segment );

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

	// Note: How far it reaches along direction, from the origin
	float GetReach( const Vec3& direction ) const;
};

// A flat side of a shape, its corners counterclockwise seen from outside
struct ShapeFace
{
	std::vector<Vec3> corners;
	Vec3              normal = Vec3::V_Up;

	// Note: Its number in the shape
	u32 index = 0;

	// Note: Past the last corner is the first again
	const Vec3& GetCorner( u64 corner ) const { return corners[corner % corners.size()]; }
};

ShapeFace MakeShapeFace( const Polytope& polytope, u32 face );
