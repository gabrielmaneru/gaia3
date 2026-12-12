#include "meshContacts.h"

#include <math/boundingBox.h>
#include <math/mathHelpers.h>
#include <math/shapes/triangle.h>
#include <physics/collisionMesh.h>
#include <physics/contacts/polytope.h>
#include <physics/contacts/roundContacts.h>
#include <physics/contacts/satContacts.h>

#include <algorithm>

namespace
{
struct TriangleContact
{
	ContactManifold manifold;

	// Note: Straight against the triangle's face, not one of its edges
	bool bOnFace = false;
};

// Note: An edge or a corner on a surface that is touched better elsewhere, as where the triangles of a curved floor
// meet, would only push along it
bool LiesOnBetter( const TriangleContact& contact, const std::vector<TriangleContact>& contacts )
{
	constexpr float kTolerance = 0.001f;

	auto getSurfacePoint = []( const ContactManifold& manifold, u32 point ) {
		return manifold.points[point].position - manifold.normal * Scalar( manifold.points[point].depth * 0.5f );
	};
	return std::any_of( contacts.begin(), contacts.end(), [&]( const TriangleContact& other ) {
		const bool bBetter = other.bOnFace || other.manifold.GetDepth() > contact.manifold.GetDepth();
		if( !bBetter || other.manifold.normal.Dot( contact.manifold.normal ) > ContactManifold::kSameNormalCos )
			return false;

		const Vec3 onSurface = getSurfacePoint( other.manifold, 0 );
		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			const float height = ( getSurfacePoint( contact.manifold, i ) - onSurface ).Dot( other.manifold.normal );
			if( height > kTolerance || height < -kTolerance )
				return false;
		}
		return true;
	} );
}

// Note: Triangles that push the same way give one manifold, with the points they share only once
void MergeContacts( const std::vector<TriangleContact>& contacts, std::vector<ContactManifold>& outManifolds )
{
	constexpr float kSamePoint = 0.001f;

	std::vector<bool> bMerged( contacts.size(), false );
	for( u64 i = 0; i < contacts.size(); ++i )
	{
		if( bMerged[i] || ( !contacts[i].bOnFace && LiesOnBetter( contacts[i], contacts ) ) )
			continue;

		ContactManifold           merged = contacts[i].manifold;
		std::vector<ContactPoint> points;
		for( u64 j = i; j < contacts.size(); ++j )
		{
			const ContactManifold& manifold = contacts[j].manifold;
			if( bMerged[j] || manifold.normal.Dot( merged.normal ) < ContactManifold::kSameNormalCos )
				continue;

			bMerged[j] = true;
			for( u32 k = 0; k < manifold.pointCount; ++k )
			{
				const ContactPoint& point  = manifold.points[k];
				auto                isSame = [&point]( const ContactPoint& other ) { return other.position.DistanceSq( point.position ) < kSamePoint * kSamePoint; };
				if( std::none_of( points.begin(), points.end(), isSame ) )
				{
					points.push_back( point );
				}
			}
		}
		merged.SetPoints( points );
		outManifolds.push_back( merged );
	}
}

bool GetTriangleContact( const Capsule& capsule, const CollisionMesh& mesh, u32 number, TriangleContact& outContact )
{
	const Triangle triangle = mesh.GetTriangle( number );
	if( !GetRoundContact( capsule, triangle, outContact.manifold ) )
		return false;

	// Note: The face gives its own normal, anything else is an edge, however near
	outContact.bOnFace = outContact.manifold.normal == -triangle.GetNormal();

	// Note: Past an edge that doesn't stick out, the triangle across it is nearer and gives its own contact
	return outContact.bOnFace || mesh.GetFarthestEdge( number, -outContact.manifold.normal ) == MeshEdge::Convex;
}

bool GetTriangleContact( const Polytope& box, const CollisionMesh& mesh, u32 number, TriangleContact& outContact )
{
	const Triangle triangle = mesh.GetTriangle( number );
	const Polytope solid( triangle );
	if( !GetSatContact( box, solid, outContact.manifold ) )
		return false;

	outContact.bOnFace = outContact.manifold.normal.Dot( triangle.GetNormal() ) < -ContactManifold::kSameNormalCos;
	if( outContact.bOnFace || mesh.GetFarthestEdge( number, -outContact.manifold.normal ) == MeshEdge::Convex )
		return true;

	// Note: The surface goes on past that edge, so out of its face instead
	outContact.bOnFace = true;
	return GetSatFaceContact( box, solid, outContact.manifold );
}

// Note: For a shape with a GetTriangleContact, around center and inside bounds
template <typename Shape>
void AddTriangleContacts( const Shape& shape, const Vec3& center, const BoundingBox& bounds, const CollisionMesh& mesh, std::vector<ContactManifold>& outManifolds )
{
	std::vector<u32> triangles;
	mesh.Query( bounds, [&triangles]( u32 triangle ) { triangles.push_back( triangle ); } );

	// Note: The tree gives them in its own order
	std::sort( triangles.begin(), triangles.end() );

	std::vector<TriangleContact> contacts;
	for( const u32 number : triangles )
	{
		const Triangle triangle = mesh.GetTriangle( number );
		if( ( center - triangle.a ).Dot( triangle.GetNormal() ) < 0.0f )
			continue;

		TriangleContact contact;
		if( !GetTriangleContact( shape, mesh, number, contact ) )
			continue;

		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			contact.manifold.points[i].feature |= static_cast<u64>( number ) << kMeshFeatureShift;
		}
		contacts.push_back( contact );
	}
	MergeContacts( contacts, outManifolds );
}
} // namespace

void AddMeshContacts( const Sphere& first, const CollisionMesh& second, std::vector<ContactManifold>& outManifolds )
{
	AddMeshContacts( Capsule( Segment( first.center, first.center ), first.radius ), second, outManifolds );
}

void AddMeshContacts( const Capsule& first, const CollisionMesh& second, std::vector<ContactManifold>& outManifolds )
{
	const Vec3  reach( first.radius, first.radius, first.radius );
	BoundingBox bounds;
	bounds.Add( Min( first.segment.a, first.segment.b ) - reach );
	bounds.Add( Max( first.segment.a, first.segment.b ) + reach );
	AddTriangleContacts( first, first.segment.GetPoint( 0.5f ), bounds, second, outManifolds );
}

void AddMeshContacts( const OrientedBox& first, const CollisionMesh& second, std::vector<ContactManifold>& outManifolds )
{
	const Polytope box( first );
	BoundingBox    bounds;
	for( u32 i = 0; i < box.vertexCount; ++i )
	{
		bounds.Add( box.vertices[i] );
	}
	AddTriangleContacts( box, first.center, bounds, second, outManifolds );
}

u32 GetMeshTriangle( const ContactPoint& point )
{
	return static_cast<u32>( point.feature >> kMeshFeatureShift );
}
