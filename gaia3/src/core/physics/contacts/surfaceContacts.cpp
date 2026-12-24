#include "surfaceContacts.h"

#include <core/math/matrixTransforms.h>
#include <core/math/shapes/orientedBox.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/collider.h>
#include <core/physics/collider/triangleCollider.h>
#include <core/physics/contacts/faceClipping.h>
#include <core/physics/contacts/gjkEpaContacts.h>
#include <core/physics/contacts/restingPoints.h>
#include <core/physics/contacts/satContacts.h>
#include <core/physics/shapes/polytope.h>
#include <core/physics/shapes/surfaceTriangle.h>

#include <optional>

namespace
{
struct TriangleContact
{
	ContactManifold manifold;

	// Note: Whether it touches the triangle's face, and not one of its edges
	bool bOnFace = false;
};

// Note: The contact point is in the middle of the overlap, and this moves it to the surface
Vec3 GetSurfacePoint( const ContactManifold& manifold, u32 point )
{
	return manifold.points[point].position - manifold.normal * Scalar( manifold.points[point].depth * 0.5f );
}

// Note: Whether all the points are on the plane of the other contact
bool LiesOn( const ContactManifold& manifold, const ContactManifold& other )
{
	constexpr float kTolerance = 0.001f;
	const Vec3      onSurface  = GetSurfacePoint( other, 0 );
	for( u32 i = 0; i < manifold.pointCount; ++i )
	{
		const float height = ( GetSurfacePoint( manifold, i ) - onSurface ).Dot( other.normal );
		if( height > kTolerance || height < -kTolerance )
			return false;
	}
	return true;
}

// Note: Whether a contact with an edge or a corner is already covered by a better one, like where the triangles of a curved floor meet. It
// would only push sideways
bool LiesOnBetter( const TriangleContact& contact, const std::vector<TriangleContact>& contacts )
{
	for( const TriangleContact& other : contacts )
	{
		const bool bBetter  = other.bOnFace || other.manifold.GetDepth() > contact.manifold.GetDepth();
		const bool bSameWay = other.manifold.normal.Dot( contact.manifold.normal ) > ContactManifold::kSameNormalCos;
		if( bBetter && !bSameWay && LiesOn( contact.manifold, other.manifold ) )
			return true;
	}
	return false;
}

void MergeContacts( const std::vector<TriangleContact>& contacts, std::vector<ContactManifold>& outManifolds )
{
	std::vector<ContactManifold> manifolds;
	std::vector<bool>            bCounted;
	for( const TriangleContact& contact : contacts )
	{
		manifolds.push_back( contact.manifold );
		bCounted.push_back( contact.bOnFace || !LiesOnBetter( contact, contacts ) );
	}
	AddMergedManifolds( manifolds, bCounted, outManifolds );
}

// Note: For a solid that overlaps the triangle. It always goes out of the front, even when another way is shorter. Returns false when
// nothing is over the triangle
bool GetFrontContact( const Collider& solid, const RigidTransform& solidPose, const Triangle& triangle, bool bLookWide, float margin, ContactManifold& outManifold )
{
	// Note: The deepest point can be far from a small triangle, so this wider tilt counts everything that faces down at it
	constexpr float kWideTilt = 1.0f;

	const ShapeFace front = MakeShapeFace( Polytope( triangle ), 0 );
	for( const float tilt : { kRestingTilt, kWideTilt } )
	{
		if( tilt == kWideTilt && !bLookWide )
			return false;

		ShapeFace solidPoints;
		GetRestingPoints( solid, solidPose, -front.normal, solidPoints, tilt );
		outManifold        = ContactManifold();
		outManifold.normal = -front.normal;
		AddClippedPoints( front, solidPoints, AxisSource::SecondFace, outManifold, margin );
		if( outManifold.pointCount > 0 )
			return true;
	}
	return false;
}

// Note: For a sphere or a capsule
bool GetRoundContact( const Collider& round, const RigidTransform& roundPose, const SurfaceTriangle& surface, float margin, TriangleContact& outContact )
{
	const TriangleCollider triangle( surface.triangle );
	if( !GetContact_ConvexConvex( round, roundPose, triangle, RigidTransform::V_Identity, outContact.manifold, margin ) )
		return false;

	// Note: The normal of a face contact is the triangle's own, except for rounding. Any other normal is from an edge
	constexpr float kFaceCos = 1.0f - 1e-6f;
	outContact.bOnFace       = -outContact.manifold.normal.Dot( surface.triangle.GetNormal() ) > kFaceCos;

	// Note: Past an edge that doesn't stick out, the triangle on the other side is closer and makes its own contact
	return outContact.bOnFace || surface.GetFarthestEdge( -outContact.manifold.normal ) == SurfaceEdge::Convex;
}

// Note: For a solid with flat faces. Boxes use SAT and the rest use GJK
bool GetSolidContact( const Collider& solid, const RigidTransform& solidPose, const Polytope* box, const SurfaceTriangle& surface, float margin, TriangleContact& outContact )
{
	const TriangleCollider triangle( surface.triangle );
	if( box != nullptr && !GetContact_PolytopePolytope( *box, Polytope( surface.triangle ), outContact.manifold, margin ) )
		return false;

	if( outContact.manifold.pointCount == 0 && !GetContact_ConvexConvex( solid, solidPose, triangle, RigidTransform::V_Identity, outContact.manifold, margin ) )
		return false;

	// Note: A triangle has no thickness, so GJK's shortest way can go out of its back
	const Vec3  toSolid    = -outContact.manifold.normal;
	const float facing     = toSolid.Dot( surface.triangle.GetNormal() );
	const bool  bOutOfBack = box == nullptr && facing < 0.0f;
	outContact.bOnFace     = facing > ContactManifold::kSameNormalCos;

	// Note: On a curve, GJK's normal is a bit off, so the points come from the triangle's own face. A curved solid that is only beside the
	// triangle rests on the next one
	if( outContact.bOnFace && solid.IsCurved() )
		return GetFrontContact( solid, solidPose, surface.triangle, false, margin, outContact.manifold );

	if( outContact.bOnFace || ( !bOutOfBack && surface.GetFarthestEdge( toSolid ) == SurfaceEdge::Convex ) )
		return true;

	// Note: The way out was through the back, or past an edge where the surface goes on, so it goes out of the face instead
	outContact.bOnFace = true;
	return GetFrontContact( solid, solidPose, surface.triangle, true, margin, outContact.manifold );
}
} // namespace

void AddSurfaceContacts( const Collider& solid, const RigidTransform& solidPose, const Collider& surface, std::vector<ContactManifold>& outManifolds, float margin )
{
	std::vector<SurfaceTriangle> triangles;
	surface.AddTriangles( GetTransformedBounds( solid, solidPose ).Grown( margin ), triangles );

	const Vec3              center = TransformPoint( solidPose, solid.GetCentroid() );
	const bool              bRound = IsRound( solid );
	std::optional<Polytope> box;
	if( solid.GetType() == ColliderType::Box )
	{
		box.emplace( static_cast<const BoxCollider&>( solid ).GetBox().Transformed( solidPose ) );
	}

	std::vector<TriangleContact> contacts;
	for( const SurfaceTriangle& triangle : triangles )
	{
		if( ( center - triangle.triangle.a ).Dot( triangle.triangle.GetNormal() ) < 0.0f )
			continue;

		TriangleContact contact;
		const bool      bTouching = bRound ? GetRoundContact( solid, solidPose, triangle, margin, contact ) : GetSolidContact( solid, solidPose, box.has_value() ? &*box : nullptr, triangle, margin, contact );
		if( !bTouching )
			continue;

		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			u32& feature = contact.manifold.points[i].feature.second;
			feature      = TriangleCollider::MakeSurfaceFeature( triangle.number, feature );
		}
		contacts.push_back( contact );
	}
	MergeContacts( contacts, outManifolds );
}
