#include "contacts.h"

#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/contacts/gjkEpaContacts.h>
#include <physics/contacts/roundContacts.h>
#include <physics/contacts/satContacts.h>
#include <physics/contacts/surfaceContacts.h>
#include <physics/shapes/polytope.h>

namespace
{
// Note: The pairs with a simpler way have their own function, and any other goes through GJK and EPA
bool GetSolidContact( const Collider& first, const Collider& second, float margin, ContactManifold& outManifold )
{
	if( first.GetType() == ColliderType::Sphere && second.GetType() == ColliderType::Sphere )
	{
		const Sphere firstSphere  = static_cast<const SphereCollider&>( first ).GetSphere( first.GetPose() );
		const Sphere secondSphere = static_cast<const SphereCollider&>( second ).GetSphere( second.GetPose() );
		return GetContact_SphereSphere( firstSphere, secondSphere, outManifold, margin );
	}

	if( IsRound( first ) && IsRound( second ) )
		return GetContact_CapsuleCapsule( MakeRoundCapsule( first ), MakeRoundCapsule( second ), outManifold, margin );

	if( first.GetType() == ColliderType::Box && second.GetType() == ColliderType::Box )
	{
		const OrientedBox firstBox  = static_cast<const BoxCollider&>( first ).GetBox( first.GetPose() );
		const OrientedBox secondBox = static_cast<const BoxCollider&>( second ).GetBox( second.GetPose() );
		if( !GetContact_PolytopePolytope( Polytope( firstBox ), Polytope( secondBox ), outManifold, margin ) )
			return false;

		return outManifold.pointCount > 0 || GetContact_ConvexConvex( first, second, outManifold, margin );
	}

	if( first.GetType() == ColliderType::Cylinder && second.GetType() == ColliderType::Sphere )
	{
		const Cylinder cylinder = static_cast<const CylinderCollider&>( first ).GetCylinder( first.GetPose() );
		const Sphere   sphere   = static_cast<const SphereCollider&>( second ).GetSphere( second.GetPose() );
		return GetContact_CylinderSphere( cylinder, sphere, outManifold, margin );
	}

	if( first.GetType() == ColliderType::Sphere && second.GetType() == ColliderType::Cylinder )
	{
		const bool bTouching = GetSolidContact( second, first, margin, outManifold );
		outManifold.Flip();
		return bTouching;
	}

	return GetContact_ConvexConvex( first, second, outManifold, margin );
}
} // namespace

void AddContacts( const Collider& first, const Collider& second, std::vector<ContactManifold>& outManifolds, float margin )
{
	if( first.IsEmpty() || second.IsEmpty() || ( first.IsSurface() && second.IsSurface() ) )
		return;

	if( second.IsSurface() )
	{
		AddSurfaceContacts( first, second, outManifolds, margin );
		return;
	}

	if( first.IsSurface() )
	{
		const u64 start = outManifolds.size();
		AddSurfaceContacts( second, first, outManifolds, margin );
		for( u64 i = start; i < outManifolds.size(); ++i )
		{
			outManifolds[i].Flip();
		}
		return;
	}

	ContactManifold manifold;
	if( GetSolidContact( first, second, margin, manifold ) )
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
