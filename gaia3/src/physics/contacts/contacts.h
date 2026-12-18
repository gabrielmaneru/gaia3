#pragma once

#include <physics/contacts/contactManifold.h>

#include <functional>
#include <vector>

class Collider;

// Note: Which pieces of two colliders count, see Collider::GetPiece. All of them without one
using ContactFilterFn = std::function<bool( const Collider& first, const Collider& second )>;

// Note: Where two colliders touch or overlap, none when they are apart. One inside the other goes out the nearest side. Several
// manifolds for a surface or a compound, and two surfaces never touch. Within the margin, apart ones also have them, with negative
// depths
void AddContacts( const Collider& first, const Collider& second, std::vector<ContactManifold>& outManifolds, float margin = 0.0f, const ContactFilterFn& filterFn = nullptr );
bool AreTouching( const Collider& first, const Collider& second, const ContactFilterFn& filterFn = nullptr );
