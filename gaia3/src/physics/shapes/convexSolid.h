#pragma once

#include <core/types.h>
#include <math/boundingBox.h>
#include <math/rigidTransform.h>
#include <math/shapes/capsule.h>
#include <math/shapes/convexHull.h>
#include <math/vector.h>
#include <physics/shapes/colliderShape.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/polytope.h>

// The corners of a convex solid, where its pose puts them. They belong to something else, which has to outlive this
struct ConvexCorners
{
	const Vec3*    corners     = nullptr;
	u32            cornerCount = 0;
	RigidTransform pose;

	Vec3 GetCorner( u32 corner ) const;

	// Note: Checks them all. Going from neighbor to neighbor is only faster past 64 or so, and can stop early where a hull
	// merged faces that were nearly flat
	u32 GetFarthest( const Vec3& direction ) const;
};

// A convex shape as GJK needs it: the corners of a polytope or a hull, with a radius around them for a round one, whose corners
// are its middle's. The polytope or the hull has to outlive it
class ConvexSolid
{
public:
	explicit ConvexSolid( const Polytope& polytope, float radius = 0.0f );
	explicit ConvexSolid( const ConvexHull& hull, const RigidTransform& pose );

	const ConvexCorners& GetCorners() const { return m_Corners; }
	float                GetRadius() const { return m_Radius; }

	// Note: The middle of its corners
	Vec3        GetCenter() const;
	BoundingBox GetBounds() const;

	// Note: Only for a round one
	Capsule GetCapsule() const;

	// Note: The one that faces direction the most. The middle of a round shape has none
	bool      HasFaces() const { return m_Hull != nullptr || m_Polytope->faceCount > 0; }
	ShapeFace GetFaceToward( const Vec3& direction ) const;

private:
	ConvexCorners     m_Corners;
	float             m_Radius   = 0.0f;
	const Polytope*   m_Polytope = nullptr;
	const ConvexHull* m_Hull     = nullptr;
};

// The convex solids a shape is made of: the pieces of a hull, or a single one for any other shape but a mesh, which isn't solid.
// The shape has to outlive it
class ShapeSolids
{
public:
	ShapeSolids( const ColliderShape& shape, const RigidTransform& pose );

	u32 GetCount() const { return m_Count; }

	// Note: This has to outlive it
	ConvexSolid GetSolid( u32 piece ) const;

private:
	const CollisionHull* m_Hull = nullptr;
	RigidTransform       m_Pose;

	// Note: When it isn't a hull
	Polytope m_Polytope;
	float    m_Radius = 0.0f;
	u32      m_Count  = 0;
};
