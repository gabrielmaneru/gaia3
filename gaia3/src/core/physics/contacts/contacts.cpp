#include "contacts.h"

#include <core/math/boundingBox.h>
#include <core/math/geometry/intersection.h>
#include <core/math/matrixTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/contacts/gjkEpaContacts.h>
#include <core/physics/contacts/roundContacts.h>
#include <core/physics/contacts/satContacts.h>
#include <core/physics/contacts/surfaceContacts.h>
#include <core/physics/shapes/polytope.h>

#include <algorithm>

namespace
{
// Note: Simple pairs have their own function. All the others use GJK and EPA
bool GetSolidContact( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, float margin, ContactManifold& outManifold )
{
	if( first.GetType() == ColliderType::Sphere && second.GetType() == ColliderType::Sphere )
	{
		const Sphere firstSphere  = static_cast<const SphereCollider&>( first ).GetSphere().Transformed( firstPose );
		const Sphere secondSphere = static_cast<const SphereCollider&>( second ).GetSphere().Transformed( secondPose );
		return GetContact_SphereSphere( firstSphere, secondSphere, outManifold, margin );
	}

	if( IsRound( first ) && IsRound( second ) )
		return GetContact_CapsuleCapsule( MakeRoundCapsule( first ).Transformed( firstPose ), MakeRoundCapsule( second ).Transformed( secondPose ), outManifold, margin );

	if( first.GetType() == ColliderType::Box && second.GetType() == ColliderType::Box )
	{
		const OrientedBox firstBox  = static_cast<const BoxCollider&>( first ).GetBox().Transformed( firstPose );
		const OrientedBox secondBox = static_cast<const BoxCollider&>( second ).GetBox().Transformed( secondPose );
		if( !GetContact_PolytopePolytope( Polytope( firstBox ), Polytope( secondBox ), outManifold, margin ) )
			return false;

		return outManifold.pointCount > 0 || GetContact_ConvexConvex( first, firstPose, second, secondPose, outManifold, margin );
	}

	if( first.GetType() == ColliderType::Cylinder && second.GetType() == ColliderType::Sphere )
	{
		const Cylinder cylinder = static_cast<const CylinderCollider&>( first ).GetCylinder().Transformed( firstPose );
		const Sphere   sphere   = static_cast<const SphereCollider&>( second ).GetSphere().Transformed( secondPose );
		return GetContact_CylinderSphere( cylinder, sphere, outManifold, margin );
	}

	if( first.GetType() == ColliderType::Sphere && second.GetType() == ColliderType::Cylinder )
	{
		const bool bTouching = GetSolidContact( second, secondPose, first, firstPose, margin, outManifold );
		outManifold.Flip();
		return bTouching;
	}

	return GetContact_ConvexConvex( first, firstPose, second, secondPose, outManifold, margin );
}

// Note: Neither collider can be a compound
void AddShapeContacts( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, float margin, std::vector<ContactManifold>& outManifolds )
{
	if( first.IsEmpty() || second.IsEmpty() || ( first.IsSurface() && second.IsSurface() ) )
		return;

	// Note: Done in the surface's space, so its triangles are used as they are
	if( first.IsSurface() || second.IsSurface() )
	{
		const Collider&              solid       = first.IsSurface() ? second : first;
		const Collider&              surface     = first.IsSurface() ? first : second;
		const RigidTransform&        solidPose   = first.IsSurface() ? secondPose : firstPose;
		const RigidTransform&        surfacePose = first.IsSurface() ? firstPose : secondPose;
		std::vector<ContactManifold> manifolds;
		AddSurfaceContacts( solid, UnTransform( surfacePose, solidPose ), surface, manifolds, margin );
		for( ContactManifold& manifold : manifolds )
		{
			if( first.IsSurface() )
			{
				manifold.Flip();
			}
			outManifolds.push_back( manifold.Transformed( surfacePose ) );
		}
		return;
	}

	ContactManifold manifold;
	if( GetSolidContact( first, firstPose, second, secondPose, margin, manifold ) )
	{
		outManifolds.push_back( manifold );
	}
}

// Where a shape of one collider touches a shape of the other
struct ShapeContact
{
	const Collider* first = nullptr;
	RigidTransform  firstPose;
	const Collider* second = nullptr;
	RigidTransform  secondPose;
	ContactManifold manifold;
	u32             group = 0;
};

float GetReach( const Collider& shape, const RigidTransform& shapePose, const Vec3& direction )
{
	SupportPointInfo farthest;
	GetTransformedSupportPoint( shape, shapePose, direction, farthest );
	return farthest.point.Dot( direction ) + shape.GetRadius();
}

// Note: Whether the other shape already keeps things as far out as the contact on this one
bool IsBehind( const Collider& shape, const RigidTransform& shapePose, const Collider& other, const RigidTransform& otherPose, const Vec3& outward )
{
	constexpr float kTolerance = 0.001f;
	return &shape != &other && GetReach( shape, shapePose, outward ) < GetReach( other, otherPose, outward ) + kTolerance;
}

// Note: Where two shapes of a compound meet, something sliding over them can touch the side of the next shape. That side is inside the
// compound, so the contact would make it trip
bool IsInside( const ShapeContact& contact, const std::vector<ShapeContact>& contacts )
{
	for( const ShapeContact& other : contacts )
	{
		const Vec3 normal   = other.manifold.normal;
		const bool bSameWay = normal.Dot( contact.manifold.normal ) > ContactManifold::kSameNormalCos;
		if( bSameWay || other.manifold.GetDepth() <= contact.manifold.GetDepth() )
			continue;

		// Note: The shape that touches both has to be convex, as any other could reach around them
		const bool bBehindFirst  = other.second == contact.second && !contact.second->IsSurface() && IsBehind( *contact.first, contact.firstPose, *other.first, other.firstPose, normal );
		const bool bBehindSecond = other.first == contact.first && !contact.first->IsSurface() && IsBehind( *contact.second, contact.secondPose, *other.second, other.secondPose, -normal );
		if( bBehindFirst || bBehindSecond )
			return true;
	}
	return false;
}

// Note: All the contacts have to be between the same two bodies
void AddMergedContacts( std::vector<ShapeContact>& contacts, std::vector<ContactManifold>& outManifolds )
{
	if( contacts.size() == 1 )
	{
		outManifolds.push_back( contacts[0].manifold );
		return;
	}

	// Note: The deepest contact goes first, as the ones merged into it take its normal
	std::stable_sort( contacts.begin(), contacts.end(), []( const ShapeContact& a, const ShapeContact& b ) { return a.manifold.GetDepth() > b.manifold.GetDepth(); } );
	std::vector<ContactManifold> manifolds;
	std::vector<bool>            bCounted;
	for( const ShapeContact& contact : contacts )
	{
		manifolds.push_back( contact.manifold );
		bCounted.push_back( !IsInside( contact, contacts ) );
	}
	AddMergedManifolds( manifolds, bCounted, outManifolds );
}

// Note: Compares each shape of one collider with the shapes of the other near it. secondPose is in the first collider's space
void AddCompoundContacts( const Collider& first, const Collider& second, const RigidTransform& secondPose, float margin, const ShapePairFn& pairFn, std::vector<ContactManifold>& outManifolds )
{
	std::vector<RigidTransform> secondPoses;
	std::vector<BoundingBox>    secondBounds;
	for( u32 i = 0; i < second.GetShapeCount(); ++i )
	{
		secondPoses.push_back( second.FindShapePose( secondPose, i ) );
		secondBounds.push_back( second.GetShape( i ).GetBounds().Transformed( secondPoses[i] ) );
	}

	std::vector<ShapeContact>    contacts;
	std::vector<ContactManifold> manifolds;
	for( u32 i = 0; i < first.GetShapeCount(); ++i )
	{
		const Collider&      firstShape     = first.GetShape( i );
		const RigidTransform firstShapePose = first.FindShapePose( RigidTransform::V_Identity, i );
		const AxisAlignedBox firstBounds( firstShape.GetBounds().Transformed( firstShapePose ) );
		for( u32 j = 0; j < secondPoses.size(); ++j )
		{
			const ShapePair pair       = pairFn ? pairFn( i, j ) : ShapePair();
			const float     pairMargin = margin + pair.reach;
			if( !pair.bCompared || !Intersects( firstBounds, AxisAlignedBox( secondBounds[j].Grown( pairMargin ) ) ) )
				continue;

			const Collider& secondShape = second.GetShape( j );
			manifolds.clear();
			AddShapeContacts( firstShape, firstShapePose, secondShape, secondPoses[j], pairMargin, manifolds );
			for( ContactManifold& manifold : manifolds )
			{
				for( u32 k = 0; k < manifold.pointCount; ++k )
				{
					ContactFeature& feature = manifold.points[k].feature;
					feature.firstShape      = i;
					feature.secondShape     = j;
				}
				contacts.push_back( { &firstShape, firstShapePose, &secondShape, secondPoses[j], manifold, pair.group } );
			}
		}
	}

	while( !contacts.empty() )
	{
		std::vector<ShapeContact> group;
		std::vector<ShapeContact> others;
		for( const ShapeContact& contact : contacts )
		{
			( contact.group == contacts.front().group ? group : others ).push_back( contact );
		}
		AddMergedContacts( group, outManifolds );
		contacts = std::move( others );
	}
}
} // namespace

void AddContacts( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, std::vector<ContactManifold>& outManifolds, float margin, const ShapePairFn& pairFn )
{
	const RigidTransform secondFromFirst = UnTransform( firstPose, secondPose );
	if( first.GetType() == ColliderType::Compound || second.GetType() == ColliderType::Compound )
	{
		AddCompoundContacts( first, second, secondFromFirst, margin, pairFn, outManifolds );
		return;
	}

	const ShapePair pair = pairFn ? pairFn( 0, 0 ) : ShapePair();
	if( pair.bCompared )
	{
		AddShapeContacts( first, RigidTransform::V_Identity, second, secondFromFirst, margin + pair.reach, outManifolds );
	}
}

bool AreTouching( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const ShapePairFn& pairFn )
{
	std::vector<ContactManifold> manifolds;
	AddContacts( first, firstPose, second, secondPose, manifolds, 0.0f, pairFn );
	return !manifolds.empty();
}
