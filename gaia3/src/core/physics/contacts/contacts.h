#pragma once

#include <core/physics/contacts/contactManifold.h>
#include <core/system/types.h>

#include <functional>
#include <vector>

class Collider;
struct RigidTransform;

// How two shapes of two colliders are compared
struct ShapePair
{
	bool bCompared = true;

	// Note: How far they can move toward each other, on top of the margin
	float reach = 0.0f;

	// Note: Those of the same group push the same two bodies, so only they become one manifold
	u32 group = 0;
};

// Note: Of the shapes with those numbers, see Collider::GetShape
using ShapePairFn = std::function<ShapePair( u32 firstShape, u32 secondShape )>;

// Note: Where two colliders touch or overlap, none when they are apart. One inside the other goes out the nearest side. Several
// manifolds for a surface or a compound, and two surfaces never touch. Within the margin, apart ones also have them, with negative
// depths. Those of the same group are together. Without a pairFn all the shapes are compared, as one group. All of it in the first
// collider's space, so they are as exact wherever both are
void AddContacts( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, std::vector<ContactManifold>& outManifolds, float margin = 0.0f, const ShapePairFn& pairFn = nullptr );
bool AreTouching( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const ShapePairFn& pairFn = nullptr );
