#pragma once

#include <core/math/vector.h>
#include <core/physics/contacts/contactManifold.h>
#include <core/physics/shapes/polytope.h>
#include <core/system/types.h>

// The direction along which two polytopes overlap the least, the shortest way to part them
struct LeastOverlap
{
	AxisSource source = AxisSource::FirstFace;

	// Note: From the first to the second
	Vec3  normal = Vec3::V_Up;
	float depth  = 0.0f;

	// Note: The face's number, or the direction of each one's edge
	u32 firstIndex  = 0;
	u32 secondIndex = 0;
};

// Note: By the separating axis theorem: two polytopes are apart when some direction has a gap between them, and only their faces'
// and the ones across two of their edges have to be tested. False when they are farther apart than the margin, and a smaller gap is
// a negative overlap
bool GetLeastOverlapSAT( const Polytope& first, const Polytope& second, LeastOverlap& outOverlap, float margin = 0.0f );

// Note: Where they touch, from their least overlap. False when they are farther apart than the margin. Apart and neither over the
// other it leaves no points, as only their closest points say where they would touch, see GetContact_ConvexConvex
bool GetContact_PolytopePolytope( const Polytope& first, const Polytope& second, ContactManifold& outManifold, float margin = 0.0f );
