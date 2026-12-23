#pragma once

#include <core/physics/contacts/contactManifold.h>
#include <core/physics/shapes/shapeFace.h>

// Note: The reference is the one that gave the normal, which source says, a face or an edge. What the incident has over it, a
// face, an edge or a single point, is cut to its sides, and the corners left below it, or above it by less than the margin, are
// the points. May leave none
void AddClippedPoints( const ShapeFace& reference, const ShapeFace& incident, AxisSource source, ContactManifold& outManifold, float margin = 0.0f );
