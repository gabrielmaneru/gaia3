#include "contacts.h"

#include <math/boundingBox.h>
#include <math/geometry/intersection.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/contacts/gjkEpaContacts.h>
#include <physics/contacts/roundContacts.h>
#include <physics/contacts/satContacts.h>
#include <physics/contacts/surfaceContacts.h>
#include <physics/shapes/polytope.h>

#include <algorithm>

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

// Note: Neither is a compound
void AddPieceContacts( const Collider& first, const Collider& second, float margin, std::vector<ContactManifold>& outManifolds )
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

// Where a piece of one collider touches one of the other
struct PieceContact
{
	const Collider* first  = nullptr;
	const Collider* second = nullptr;
	ContactManifold manifold;
};

float GetReach( const Collider& piece, const Vec3& direction )
{
	SupportPointInfo farthest;
	piece.GetSupportPoint( direction, farthest );
	return farthest.point.Dot( direction ) + piece.GetRadius();
}

// Note: Whether what touches both pieces from outward is already held away from the first one by the second, as that one is at least
// as far out
bool IsBehind( const Collider& piece, const Collider& other, const Vec3& outward )
{
	constexpr float kTolerance = 0.001f;
	return &piece != &other && GetReach( piece, outward ) < GetReach( other, outward ) + kTolerance;
}

// Note: Where two pieces meet, what moves over the line can touch the side of the next one, which is inside the compound. It would
// trip on it
bool IsInside( const PieceContact& contact, const std::vector<PieceContact>& contacts )
{
	for( const PieceContact& other : contacts )
	{
		const Vec3 normal   = other.manifold.normal;
		const bool bSameWay = normal.Dot( contact.manifold.normal ) > ContactManifold::kSameNormalCos;
		if( bSameWay || other.manifold.GetDepth() <= contact.manifold.GetDepth() )
			continue;

		// Note: The one that touches both has to be convex, or it could go around
		const bool bBehindFirst  = other.second == contact.second && !contact.second->IsSurface() && IsBehind( *contact.first, *other.first, normal );
		const bool bBehindSecond = other.first == contact.first && !contact.first->IsSurface() && IsBehind( *contact.second, *other.second, -normal );
		if( bBehindFirst || bBehindSecond )
			return true;
	}
	return false;
}

// Note: Each piece of one that is near the other, against each piece of that one
void AddCompoundContacts( const Collider& first, const Collider& second, float margin, const ContactFilterFn& filterFn, std::vector<ContactManifold>& outManifolds )
{
	std::vector<BoundingBox> secondBounds;
	for( u32 i = 0; i < second.GetPieceCount(); ++i )
	{
		secondBounds.push_back( second.GetPieceBounds( i ).Grown( margin ) );
	}

	std::vector<PieceContact>    contacts;
	std::vector<ContactManifold> manifolds;
	for( u32 i = 0; i < first.GetPieceCount(); ++i )
	{
		const Collider&      firstPiece = first.GetPiece( i );
		const AxisAlignedBox firstBounds( first.GetPieceBounds( i ) );
		for( u32 j = 0; j < second.GetPieceCount(); ++j )
		{
			const Collider& secondPiece = second.GetPiece( j );
			if( !Intersects( firstBounds, AxisAlignedBox( secondBounds[j] ) ) || ( filterFn && !filterFn( firstPiece, secondPiece ) ) )
				continue;

			manifolds.clear();
			AddPieceContacts( firstPiece, secondPiece, margin, manifolds );
			for( ContactManifold& manifold : manifolds )
			{
				for( u32 k = 0; k < manifold.pointCount; ++k )
				{
					ContactFeature& feature = manifold.points[k].feature;
					feature.first           = first.GetType() == ColliderType::Compound ? CompoundCollider::MakePieceFeature( i, feature.first ) : feature.first;
					feature.second          = second.GetType() == ColliderType::Compound ? CompoundCollider::MakePieceFeature( j, feature.second ) : feature.second;
				}
				contacts.push_back( { &firstPiece, &secondPiece, manifold } );
			}
		}
	}

	if( contacts.size() == 1 )
	{
		outManifolds.push_back( contacts[0].manifold );
		return;
	}

	// Note: The deepest first, as the ones pushing the same way take its normal
	std::stable_sort( contacts.begin(), contacts.end(), []( const PieceContact& a, const PieceContact& b ) { return a.manifold.GetDepth() > b.manifold.GetDepth(); } );
	manifolds.clear();
	std::vector<bool> bCounted;
	for( const PieceContact& contact : contacts )
	{
		manifolds.push_back( contact.manifold );
		bCounted.push_back( !IsInside( contact, contacts ) );
	}
	AddMergedManifolds( manifolds, bCounted, outManifolds );
}
} // namespace

void AddContacts( const Collider& first, const Collider& second, std::vector<ContactManifold>& outManifolds, float margin, const ContactFilterFn& filterFn )
{
	if( first.GetType() == ColliderType::Compound || second.GetType() == ColliderType::Compound )
	{
		AddCompoundContacts( first, second, margin, filterFn, outManifolds );
	}
	else if( !filterFn || filterFn( first, second ) )
	{
		AddPieceContacts( first, second, margin, outManifolds );
	}
}

bool AreTouching( const Collider& first, const Collider& second, const ContactFilterFn& filterFn )
{
	std::vector<ContactManifold> manifolds;
	AddContacts( first, second, manifolds, 0.0f, filterFn );
	return !manifolds.empty();
}
