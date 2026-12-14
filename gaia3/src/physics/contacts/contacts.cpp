#include "contacts.h"

#include <math/matrixTransforms.h>
#include <physics/contacts/gjkEpaContacts.h>
#include <physics/contacts/meshContacts.h>
#include <physics/contacts/roundContacts.h>
#include <physics/contacts/satContacts.h>
#include <physics/shapes/colliderShape.h>
#include <physics/shapes/collisionMesh.h>
#include <physics/shapes/convexSolid.h>
#include <physics/shapes/polytope.h>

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

// Note: Which pieces of their hulls touch
void SetPieces( u32 firstPiece, u32 secondPiece, ContactManifold& inOutManifold )
{
	for( u32 i = 0; i < inOutManifold.pointCount; ++i )
	{
		inOutManifold.points[i].feature |= static_cast<u64>( ( firstPiece & 0xf ) | ( secondPiece & 0xf ) << 4 ) << kPieceFeatureShift;
	}
}

// Note: For any two shapes when one is a hull, with a manifold for each pair of pieces that touch. A mesh has to be the second and
// the first be in its space
void AddHullContacts( const ColliderShape& first, const RigidTransform& firstPose, const ColliderShape& second, const RigidTransform& secondPose, std::vector<ContactManifold>& outManifolds )
{
	const ShapeSolids firstSolids( first, firstPose );
	if( second.type == ColliderType::Mesh )
	{
		for( u32 i = 0; second.mesh != nullptr && i < firstSolids.GetCount(); ++i )
		{
			const u64 start = outManifolds.size();
			AddMeshContacts( firstSolids.GetSolid( i ), *second.mesh, outManifolds );
			for( u64 j = start; j < outManifolds.size(); ++j )
			{
				SetPieces( i, 0, outManifolds[j] );
			}
		}
		return;
	}

	const ShapeSolids secondSolids( second, secondPose );
	for( u32 i = 0; i < firstSolids.GetCount(); ++i )
	{
		for( u32 j = 0; j < secondSolids.GetCount(); ++j )
		{
			ContactManifold manifold;
			if( GetContact_ConvexConvex( firstSolids.GetSolid( i ), secondSolids.GetSolid( j ), manifold ) )
			{
				SetPieces( i, j, manifold );
				outManifolds.push_back( manifold );
			}
		}
	}
}
} // namespace

bool GetContact( const Sphere& first, const Sphere& second, ContactManifold& outManifold )
{
	return GetContact_SphereSphere( first, second, outManifold );
}

bool GetContact( const Sphere& first, const OrientedBox& second, ContactManifold& outManifold )
{
	return GetContact_CapsuleBox( MakeCapsule( first ), second, outManifold );
}

bool GetContact( const Sphere& first, const Capsule& second, ContactManifold& outManifold )
{
	return GetContact_CapsuleCapsule( MakeCapsule( first ), second, outManifold );
}

bool GetContact( const OrientedBox& first, const Sphere& second, ContactManifold& outManifold )
{
	return GetFlippedContact( first, second, outManifold );
}

bool GetContact( const OrientedBox& first, const OrientedBox& second, ContactManifold& outManifold )
{
	return GetContact_PolytopePolytope( Polytope( first ), Polytope( second ), outManifold );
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
	return GetContact_CapsuleBox( first, second, outManifold );
}

bool GetContact( const Capsule& first, const Capsule& second, ContactManifold& outManifold )
{
	return GetContact_CapsuleCapsule( first, second, outManifold );
}

void AddContacts( const ColliderShape& first, const RigidTransform& firstPose, const ColliderShape& second, const RigidTransform& secondPose, std::vector<ContactManifold>& outManifolds )
{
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

	if( second.type == ColliderType::Hull )
	{
		AddHullContacts( first, firstPose, second, secondPose, outManifolds );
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
	case ColliderType::Hull:
		AddHullContacts( first, pose, second, secondPose, outManifolds );
		break;
	case ColliderType::Mesh:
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
