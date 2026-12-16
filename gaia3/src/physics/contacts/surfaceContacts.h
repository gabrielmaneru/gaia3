#pragma once

#include <core/types.h>
#include <physics/contacts/contactManifold.h>

#include <vector>

class Collider;

// Note: Adds one manifold for each direction a solid collider touches a surface from. One with its center behind a triangle
// doesn't touch it, and the edges inside a flat surface count as the surface, so nothing catches on them
void AddSurfaceContacts( const Collider& first, const Collider& surface, std::vector<ContactManifold>& outManifolds );

// Note: The number of the surface's triangle that made one of those points
u32 GetTriangleNumber( const ContactPoint& point );
