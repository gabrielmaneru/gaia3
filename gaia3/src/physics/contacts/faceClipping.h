#pragma once

#include <math/shapes/capsule.h>
#include <physics/contacts/contactManifold.h>
#include <physics/shapes/polytope.h>

// Note: The reference is the one whose face gave the normal, which source says. The incident's face that looks back at it is cut
// to its sides, and the corners left below it are the points. May leave none
void AddFacePoints( const ShapeFace& reference, const ShapeFace& incident, AxisSource source, ContactManifold& outManifold );

// Note: For a capsule as the first. The part of its segment over the face, with a point at each end that reaches it, as one lying
// on a face would rock on a single point. False when none does
bool AddFacePoints( const Capsule& capsule, const ShapeFace& face, ContactManifold& outManifold );
