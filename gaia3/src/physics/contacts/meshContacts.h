#pragma once

#include <core/types.h>
#include <math/shapes/capsule.h>
#include <math/shapes/orientedBox.h>
#include <math/shapes/sphere.h>
#include <physics/contacts/contactManifold.h>

#include <vector>

class CollisionMesh;
class ConvexSolid;

// Note: Adds one manifold for each direction it touches the mesh from. A shape with its center behind a triangle
// doesn't touch it, and the edges inside a flat surface count as the surface, so nothing catches on them
void AddMeshContacts( const Sphere& first, const CollisionMesh& second, std::vector<ContactManifold>& outManifolds );
void AddMeshContacts( const Capsule& first, const CollisionMesh& second, std::vector<ContactManifold>& outManifolds );
void AddMeshContacts( const OrientedBox& first, const CollisionMesh& second, std::vector<ContactManifold>& outManifolds );

// Note: For the piece of a hull
void AddMeshContacts( const ConvexSolid& first, const CollisionMesh& second, std::vector<ContactManifold>& outManifolds );

// Note: The mesh's triangle that made one of those points
u32 GetMeshTriangle( const ContactPoint& point );
