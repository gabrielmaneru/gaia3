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

	// Note: Straight against the triangle's face, not one of its edges
	bool bOnFace = false;
};

// Note: The point is halfway into the overlap, and this is on the surface
Vec3 GetSurfacePoint( const ContactManifold& manifold, u32 point )
{
	return manifold.points[point].position - manifold.normal * Scalar( manifold.points[point].depth * 0.5f );
}

// Note: Whether every point is on the plane that the other one touches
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

// Note: An edge or a corner on a surface that is touched better elsewhere, as where the triangles of a curved floor
// meet, would only push along it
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

// Note: For one that is known to overlap the triangle, out of its front even when another way is shorter. False when nothing is
// over it
bool GetFrontContact( const Collider& solid, const RigidTransform& solidPose, const Triangle& triangle, bool bLookWide, float margin, ContactManifold& outManifold )
{
	// Note: What goes in the deepest can be far from a small triangle, and then all that looks down at it counts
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

	// Note: The face gives its own normal but for rounding, anything else is an edge, however near
	constexpr float kFaceCos = 1.0f - 1e-6f;
	outContact.bOnFace       = -outContact.manifold.normal.Dot( surface.triangle.GetNormal() ) > kFaceCos;

	// Note: Past an edge that doesn't stick out, the triangle across it is nearer and gives its own contact
	return outContact.bOnFace || surface.GetFarthestEdge( -outContact.manifold.normal ) == SurfaceEdge::Convex;
}

// Note: For one with flat faces, by SAT when it is a box and by GJK without one
bool GetSolidContact( const Collider& solid, const RigidTransform& solidPose, const Polytope* box, const SurfaceTriangle& surface, float margin, TriangleContact& outContact )
{
	const TriangleCollider triangle( surface.triangle );
	if( box != nullptr && !GetContact_PolytopePolytope( *box, Polytope( surface.triangle ), outContact.manifold, margin ) )
		return false;

	if( outContact.manifold.pointCount == 0 && !GetContact_ConvexConvex( solid, solidPose, triangle, RigidTransform::V_Identity, outContact.manifold, margin ) )
		return false;

	// Note: A triangle has no thickness, so for GJK the shortest way can be out of its back
	const Vec3  toSolid    = -outContact.manifold.normal;
	const float facing     = toSolid.Dot( surface.triangle.GetNormal() );
	const bool  bOutOfBack = box == nullptr && facing < 0.0f;
	outContact.bOnFace     = facing > ContactManifold::kSameNormalCos;

	// Note: Around a curve GJK's normal is a bit off, so the points come from the face's own. A curve only beside the triangle
	// rests on the one next to it
	if( outContact.bOnFace && solid.IsCurved() )
		return GetFrontContact( solid, solidPose, surface.triangle, false, margin, outContact.manifold );

	if( outContact.bOnFace || ( !bOutOfBack && surface.GetFarthestEdge( toSolid ) == SurfaceEdge::Convex ) )
		return true;

	// Note: Out of its back, or past an edge where the surface goes on, so out of its face instead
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
