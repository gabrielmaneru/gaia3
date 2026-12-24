#pragma once

#include <core/physics/contacts/contactManifold.h>
#include <core/system/types.h>

#include <functional>
#include <vector>

class Collider;
struct RigidTransform;

// Settings for comparing a shape of one collider with a shape of another
struct ShapePair
{
	bool bCompared = true;

	// Note: How far the two shapes can move toward each other, added to the margin
	float reach = 0.0f;

	// Note: Only shapes with the same group are merged into one manifold, as they are on the same two bodies
	u32 group = 0;
};

// Note: Takes the index of each shape, see Collider::GetShape
using ShapePairFn = std::function<ShapePair( u32 firstShape, u32 secondShape )>;

// Note: Adds the contacts of two colliders, in the first collider's space so they are as exact far from the origin. Surfaces and compounds
// can have several. Two surfaces never touch. Colliders closer than the margin also have contacts, with negative depths. When one is
// inside the other, the contact points out of the nearest side. pairFn can skip or group pairs of shapes, and without it all of them
// are compared as one group
void AddContacts( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, std::vector<ContactManifold>& outManifolds, float margin = 0.0f, const ShapePairFn& pairFn = nullptr );
bool AreTouching( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const ShapePairFn& pairFn = nullptr );
