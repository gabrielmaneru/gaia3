#pragma once

#include <core/math/rigidTransform.h>
#include <core/physics/contacts/contacts.h>

#include <vector>

// Note: Like AddContacts, but the contacts are in the world
inline void AddWorldContacts( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, std::vector<ContactManifold>& outManifolds, float margin = 0.0f, const ShapePairFn& pairFn = nullptr )
{
	std::vector<ContactManifold> manifolds;
	AddContacts( first, firstPose, second, secondPose, manifolds, margin, pairFn );
	for( const ContactManifold& manifold : manifolds )
	{
		outManifolds.push_back( manifold.Transformed( firstPose ) );
	}
}
