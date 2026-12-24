#pragma once

#include <core/physics/contacts/contactManifold.h>
#include <core/physics/shapes/shapeFace.h>

// Note: Adds the contact points between two faces. The reference is the one that gave the normal, a face or an edge. The incident, a face,
// an edge or a point, is cut to the reference's sides, and what is left under the reference or within the margin are the points.
// There may be none
void AddClippedPoints( const ShapeFace& reference, const ShapeFace& incident, AxisSource source, ContactManifold& outManifold, float margin = 0.0f );
