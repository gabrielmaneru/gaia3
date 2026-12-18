#pragma once

#include <physics/contacts/contactManifold.h>

#include <vector>

class Collider;

// Note: Where two colliders touch or overlap, none when they are apart. One inside the other goes out the nearest side. Several
// manifolds for a surface, and two surfaces never touch. Within the margin, apart ones also have them, with negative depths
void AddContacts( const Collider& first, const Collider& second, std::vector<ContactManifold>& outManifolds, float margin = 0.0f );
bool AreTouching( const Collider& first, const Collider& second );
