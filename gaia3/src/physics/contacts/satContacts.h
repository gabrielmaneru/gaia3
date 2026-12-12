#pragma once

#include <core/types.h>
#include <math/vector.h>
#include <physics/contacts/contactManifold.h>
#include <physics/contacts/polytope.h>

enum class AxisSource : u8
{
	FirstFace,
	SecondFace,
	Edges
};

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

// Note: Where two polytopes touch by the separating axis theorem, false when they are apart
bool GetSatContact( const Polytope& first, const Polytope& second, ContactManifold& outManifold );

// Note: The same for two that are known to overlap, out of the second's first face even when another way is shorter.
// False when nothing is over that face
bool GetSatFaceContact( const Polytope& first, const Polytope& second, ContactManifold& outManifold );

// Note: The two steps of GetSatContact. False when some direction has them apart
bool GetLeastOverlap( const Polytope& first, const Polytope& second, LeastOverlap& outOverlap );
void MakeManifold( const Polytope& first, const Polytope& second, const LeastOverlap& overlap, ContactManifold& outManifold );

// Note: Along the second's first face, for two that are known to overlap
LeastOverlap GetFaceOverlap( const Polytope& first, const Polytope& second );

// Note: What made a contact point, kMeshFeatureShift and up are left for a mesh's triangle
constexpr u32 kMeshFeatureShift = 18;
u64           MakeContactFeature( AxisSource source, u32 first, u32 second, u32 sideBefore = 0, u32 sideAfter = 0 );
