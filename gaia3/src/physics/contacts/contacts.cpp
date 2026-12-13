#include "contacts.h"

#include <math/matrixTransforms.h>
#include <physics/colliderShape.h>
#include <physics/collisionMesh.h>
#include <physics/contacts/meshContacts.h>
#include <physics/contacts/polytope.h>
#include <physics/contacts/roundContacts.h>
#include <physics/contacts/satContacts.h>

namespace
{
// Note: One whose ends meet
Capsule MakeCapsule( const Sphere& sphere )
{
	return Capsule( Segment( sphere.center, sphere.center ), sphere.radius );
}

// Note: For the pairs whose function takes them in the other order
template <typename First, typename Second>
bool GetFlippedContact( const First& first, const Second& second, ContactManifold& outManifold )
{
	const bool bTouching = GetContact( second, first, outManifold );
	outManifold.Flip();
	return bTouching;
}

template <typename First, typename Second>
void AddContact( const First& first, const Second& second, std::vector<ContactManifold>& outManifolds )
{
	ContactManifold manifold;
	if( GetContact( first, second, manifold ) )
	{
		outManifolds.push_back( manifold );
	}
}

template <typename First>
void AddContactsWith( const First& first, const ColliderShape& second, const RigidTransform& secondPose, std::vector<ContactManifold>& outManifolds )
{
	switch( second.type )
	{
	case ColliderType::Sphere:
		AddContact( first, second.GetSphere( secondPose ), outManifolds );
		break;
	case ColliderType::Box:
		AddContact( first, second.GetBox( secondPose ), outManifolds );
		break;
	case ColliderType::Capsule:
		AddContact( first, second.GetCapsule( secondPose ), outManifolds );
		break;
	case ColliderType::Mesh:
		if( second.mesh != nullptr )
		{
			AddMeshContacts( first, *second.mesh, outManifolds );
		}
		break;
	case ColliderType::Hull:
		break;
	}
}
} // namespace

bool GetContact( const Sphere& first, const Sphere& second, ContactManifold& outManifold )
{
	return GetRoundContact( first, second, outManifold );
}

bool GetContact( const Sphere& first, const OrientedBox& second, ContactManifold& outManifold )
{
	return GetRoundContact( MakeCapsule( first ), second, outManifold );
}

bool GetContact( const Sphere& first, const Capsule& second, ContactManifold& outManifold )
{
	return GetRoundContact( MakeCapsule( first ), second, outManifold );
}

bool GetContact( const OrientedBox& first, const Sphere& second, ContactManifold& outManifold )
{
	return GetFlippedContact( first, second, outManifold );
}

bool GetContact( const OrientedBox& first, const OrientedBox& second, ContactManifold& outManifold )
{
	return GetSatContact( Polytope( first ), Polytope( second ), outManifold );
}

bool GetContact( const OrientedBox& first, const Capsule& second, ContactManifold& outManifold )
{
	return GetFlippedContact( first, second, outManifold );
}

bool GetContact( const Capsule& first, const Sphere& second, ContactManifold& outManifold )
{
	return GetFlippedContact( first, second, outManifold );
}

bool GetContact( const Capsule& first, const OrientedBox& second, ContactManifold& outManifold )
{
	return GetRoundContact( first, second, outManifold );
}

bool GetContact( const Capsule& first, const Capsule& second, ContactManifold& outManifold )
{
	return GetRoundContact( first, second, outManifold );
}

void AddContacts( const ColliderShape& first, const RigidTransform& firstPose, const ColliderShape& second, const RigidTransform& secondPose, std::vector<ContactManifold>& outManifolds )
{
	// Todo: Hulls with GJK and EPA
	if( first.type == ColliderType::Hull || second.type == ColliderType::Hull )
		return;

	const u64 start = outManifolds.size();
	if( first.type == ColliderType::Mesh )
	{
		if( second.type == ColliderType::Mesh )
			return;

		AddContacts( second, secondPose, first, firstPose, outManifolds );
		for( u64 i = start; i < outManifolds.size(); ++i )
		{
			outManifolds[i].Flip();
		}
		return;
	}

	// Note: Against a mesh both move to its space, where its triangles and its tree are
	const bool           bMesh = second.type == ColliderType::Mesh;
	const RigidTransform pose  = bMesh ? Inverse( secondPose ) * firstPose : firstPose;
	switch( first.type )
	{
	case ColliderType::Sphere:
		AddContactsWith( first.GetSphere( pose ), second, secondPose, outManifolds );
		break;
	case ColliderType::Box:
		AddContactsWith( first.GetBox( pose ), second, secondPose, outManifolds );
		break;
	case ColliderType::Capsule:
		AddContactsWith( first.GetCapsule( pose ), second, secondPose, outManifolds );
		break;
	case ColliderType::Mesh:
	case ColliderType::Hull:
		break;
	}

	for( u64 i = start; bMesh && i < outManifolds.size(); ++i )
	{
		ContactManifold& manifold = outManifolds[i];
		manifold.normal           = TransformDirection( secondPose, manifold.normal );
		for( u32 j = 0; j < manifold.pointCount; ++j )
		{
			manifold.points[j].position = TransformPoint( secondPose, manifold.points[j].position );
		}
	}
}
