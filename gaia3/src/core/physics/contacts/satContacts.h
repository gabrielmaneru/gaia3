#pragma once

#include <core/math/vector.h>
#include <core/physics/contacts/contactManifold.h>
#include <core/physics/shapes/polytope.h>
#include <core/system/types.h>

// The direction in which two polytopes overlap the least, which is the shortest way to separate them
struct LeastOverlap
{
	AxisSource source = AxisSource::FirstFace;

	// Note: From the first to the second
	Vec3  normal = Vec3::V_Up;
	float depth  = 0.0f;

	// Note: The index of the face, or of each polytope's edge direction
	u32 firstIndex  = 0;
	u32 secondIndex = 0;
};

// Note: The separating axis theorem: if two polytopes are apart, one of their face normals or a direction across an edge of each has a gap.
// So testing those is enough. Returns false when they are farther apart than the margin. A smaller gap is a negative overlap
bool GetLeastOverlapSAT( const Polytope& first, const Polytope& second, LeastOverlap& outOverlap, float margin = 0.0f );

// Note: Where two polytopes touch, from their least overlap. Returns false when they are farther apart than the margin. It leaves no points
// when they are apart and not over each other, and then GetContact_ConvexConvex finds them
bool GetContact_PolytopePolytope( const Polytope& first, const Polytope& second, ContactManifold& outManifold, float margin = 0.0f );
