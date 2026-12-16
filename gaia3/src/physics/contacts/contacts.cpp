#include "contacts.h"

#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/contacts/gjkEpaContacts.h>
#include <physics/contacts/roundContacts.h>
#include <physics/contacts/satContacts.h>
#include <physics/contacts/surfaceContacts.h>
#include <physics/shapes/polytope.h>

namespace
{
// Note: The pairs with a simpler way have their own function, and any other goes through GJK and EPA
bool GetSolidContact( const Collider& first, const Collider& second, ContactManifold& outManifold )
{
	if( first.GetType() == ColliderType::Sphere && second.GetType() == ColliderType::Sphere )
	{
		const Sphere firstSphere  = static_cast<const SphereCollider&>( first ).GetSphere( first.GetPose() );
		const Sphere secondSphere = static_cast<const SphereCollider&>( second ).GetSphere( second.GetPose() );
		return GetContact_SphereSphere( firstSphere, secondSphere, outManifold );
	}

	if( IsRound( first ) && IsRound( second ) )
		return GetContact_CapsuleCapsule( MakeRoundCapsule( first ), MakeRoundCapsule( second ), outManifold );

	if( first.GetType() == ColliderType::Box && second.GetType() == ColliderType::Box )
	{
		const OrientedBox firstBox  = static_cast<const BoxCollider&>( first ).GetBox( first.GetPose() );
		const OrientedBox secondBox = static_cast<const BoxCollider&>( second ).GetBox( second.GetPose() );
		return GetContact_PolytopePolytope( Polytope( firstBox ), Polytope( secondBox ), outManifold );
	}

	return GetContact_ConvexConvex( first, second, outManifold );
}
} // namespace

void AddContacts( const Collider& first, const Collider& second, std::vector<ContactManifold>& outManifolds )
{
	if( first.IsEmpty() || second.IsEmpty() || ( first.IsSurface() && second.IsSurface() ) )
		return;

	if( second.IsSurface() )
	{
		AddSurfaceContacts( first, second, outManifolds );
		return;
	}

	if( first.IsSurface() )
	{
		const u64 start = outManifolds.size();
		AddSurfaceContacts( second, first, outManifolds );
		for( u64 i = start; i < outManifolds.size(); ++i )
		{
			outManifolds[i].Flip();
		}
		return;
	}

	ContactManifold manifold;
	if( GetSolidContact( first, second, manifold ) )
	{
		outManifolds.push_back( manifold );
	}
}

bool AreTouching( const Collider& first, const Collider& second )
{
	std::vector<ContactManifold> manifolds;
	AddContacts( first, second, manifolds );
	return !manifolds.empty();
}
