#include "shapeQueries.h"

#include <math/geometry/closestPoint.h>
#include <math/mathDefines.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/colliderShape.h>
#include <physics/collisionMesh.h>
#include <physics/contacts/contacts.h>
#include <physics/contacts/satContacts.h>

#include <cfloat>
#include <math.h>
#include <vector>

namespace
{
// Note: The cosine under which a move goes along a surface instead of into it
constexpr float kGrazingCos = 1e-4f;

// Note: The gap between convex shapes closes slower and slower, so moving by what is left at the present speed never goes
// past the hit, and gets there in a few steps. second is a triangle, a box or the middle of a round shape, which has
// secondRadius around it
template <typename Second>
bool CastRound( const Capsule& first, const Second& second, float secondRadius, const Vec3& direction, float maxDistance, RayHit& outHit )
{
	constexpr int   kMaxSteps  = 32;
	constexpr float kTolerance = 1e-4f;

	float distance = 0.0f;
	for( int step = 0; step < kMaxSteps; ++step )
	{
		const Vec3 offset = direction * Scalar( distance );
		Vec3       onFirst;
		Vec3       onSecond;
		GetClosestPoints( Segment( first.segment.a + offset, first.segment.b + offset ), second, onFirst, onSecond );

		// Note: Partly through the front of a triangle already, which can't stop it
		const float gap = onFirst.Distance( onSecond ) - first.radius - secondRadius;
		if( gap < -kTolerance )
			return false;

		const Vec3  toSecond = NormalizeSafe( onSecond - onFirst );
		const float speed    = toSecond.Dot( direction );
		if( speed < kGrazingCos )
			return false;

		if( gap < kTolerance )
		{
			outHit.distance = distance;
			outHit.point    = onSecond - toSecond * Scalar( secondRadius );
			outHit.normal   = -toSecond;
			return true;
		}

		distance += gap / speed;
		if( distance > maxDistance )
			return false;
	}
	return false;
}
// When two polytopes touch while one moves, after the last axis that has them apart and before the first that will
struct PolytopeSweep
{
	float        enter = -FLT_MAX;
	float        exit  = FLT_MAX;
	LeastOverlap enterAxis;
};

// Note: False when the axis always has them apart
bool SweepAxis( const Polytope& first, const Polytope& second, const Vec3& direction, const LeastOverlap& axis, PolytopeSweep& inOutSweep )
{
	// Note: Below 0 they are apart
	const float depth = first.GetReach( axis.normal ) + second.GetReach( -axis.normal );
	const float speed = axis.normal.Dot( direction );
	if( fabsf( speed ) < kGrazingCos )
		return depth >= 0.0f;

	// Note: By more than rounding, so a face keeps it over edges that give the same
	constexpr float kGain    = 1e-5f;
	const float     distance = -depth / speed;
	if( speed < 0.0f )
	{
		inOutSweep.exit = Min( inOutSweep.exit, distance );
	}
	else if( distance > inOutSweep.enter + kGain )
	{
		inOutSweep.enter     = distance;
		inOutSweep.enterAxis = axis;
	}
	return inOutSweep.enter <= inOutSweep.exit;
}

bool SweepPolytopes( const Polytope& first, const Polytope& second, const Vec3& direction, PolytopeSweep& outSweep )
{
	for( u32 i = 0; i < first.faceCount; ++i )
	{
		if( !SweepAxis( first, second, direction, { AxisSource::FirstFace, first.faces[i].normal, 0.0f, i, 0 }, outSweep ) )
			return false;
	}

	for( u32 i = 0; i < second.faceCount; ++i )
	{
		if( !SweepAxis( first, second, direction, { AxisSource::SecondFace, -second.faces[i].normal, 0.0f, 0, i }, outSweep ) )
			return false;
	}

	// Note: A triangle has no back face, and the first one leaves it behind there
	if( second.bOneSided && !SweepAxis( first, second, direction, { AxisSource::SecondFace, second.faces[0].normal, 0.0f, 0, 0 }, outSweep ) )
		return false;

	for( u32 i = 0; i < first.directionCount; ++i )
	{
		for( u32 j = 0; j < second.directionCount; ++j )
		{
			// Note: The faces already cover parallel edges
			const Vec3 across = Cross( first.directions[i], second.directions[j] );
			if( across.LengthSq() < eps_6 )
				continue;

			const Vec3 normal = Normalize( across );
			if( !SweepAxis( first, second, direction, { AxisSource::Edges, normal, 0.0f, i, j }, outSweep ) || !SweepAxis( first, second, direction, { AxisSource::Edges, -normal, 0.0f, i, j }, outSweep ) )
				return false;
		}
	}
	return true;
}
bool CastBox( const OrientedBox& first, const Polytope& second, const Vec3& direction, float maxDistance, RayHit& outHit )
{
	// Note: Under 0 they overlap from the start, and the caller knows what to do with that
	PolytopeSweep sweep;
	if( !SweepPolytopes( Polytope( first ), second, direction, sweep ) || sweep.enter < 0.0f || sweep.enter > maxDistance )
		return false;

	// Note: A bit further in, so every corner of a face that lands flat touches
	constexpr float kFurther = 0.001f;
	OrientedBox     moved    = first;
	moved.center += direction * Scalar( sweep.enter + kFurther );
	sweep.enterAxis.depth = kFurther * sweep.enterAxis.normal.Dot( direction );

	ContactManifold manifold;
	MakeManifold( Polytope( moved ), second, sweep.enterAxis, manifold );
	Vec3 sum = Vec3::V_Zero;
	for( u32 i = 0; i < manifold.pointCount; ++i )
	{
		sum += manifold.points[i].position;
	}

	outHit.distance = sweep.enter;
	outHit.normal   = -sweep.enterAxis.normal;
	outHit.point    = sum * Scalar( 1.0f / static_cast<float>( manifold.pointCount ) ) + outHit.normal * Scalar( sweep.enterAxis.depth * 0.5f );
	return true;
}

bool CastAt( const Capsule& first, const Capsule& second, const Vec3& direction, float maxDistance, RayHit& outHit )
{
	return CastRound( first, second.segment, second.radius, direction, maxDistance, outHit );
}

bool CastAt( const Capsule& first, const OrientedBox& second, const Vec3& direction, float maxDistance, RayHit& outHit )
{
	return CastRound( first, second, 0.0f, direction, maxDistance, outHit );
}

bool CastAt( const Capsule& first, const Triangle& second, const Vec3& direction, float maxDistance, RayHit& outHit )
{
	return CastRound( first, second, 0.0f, direction, maxDistance, outHit );
}

// Note: As if the round one moved toward the box instead
bool CastAt( const OrientedBox& first, const Capsule& second, const Vec3& direction, float maxDistance, RayHit& outHit )
{
	if( !CastAt( second, first, -direction, maxDistance, outHit ) )
		return false;

	outHit.point += direction * Scalar( outHit.distance );
	outHit.normal = -outHit.normal;
	return true;
}
bool CastAt( const OrientedBox& first, const OrientedBox& second, const Vec3& direction, float maxDistance, RayHit& outHit )
{
	return CastBox( first, Polytope( second ), direction, maxDistance, outHit );
}

bool CastAt( const OrientedBox& first, const Triangle& second, const Vec3& direction, float maxDistance, RayHit& outHit )
{
	return CastBox( first, Polytope( second ), direction, maxDistance, outHit );
}

// Note: Everything in the mesh's space. bounds is the shape's box
template <typename Shape>
bool CastAtMesh( const Shape& first, const BoundingBox& bounds, const CollisionMesh& mesh, const Vec3& direction, float maxDistance, RayHit& outHit )
{
	const Vec3 center         = bounds.GetCenter();
	auto       testTriangleFn = [&]( u32 number, float& distance ) {
		const Triangle triangle = mesh.GetTriangle( number );
		const Vec3     normal   = triangle.GetNormal();
		if( normal.Dot( direction ) > -kGrazingCos || ( center - triangle.a ).Dot( normal ) < 0.0f )
			return false;

		RayHit hit;
		if( !CastAt( first, triangle, direction, distance, hit ) )
			return false;

		// Note: The surface goes on past an edge that doesn't stick out, so it stops the shape as its face does
		if( mesh.GetFarthestEdge( number, hit.normal ) != MeshEdge::Convex )
		{
			hit.normal = normal;
		}
		distance = hit.distance;
		outHit   = hit;
		return true;
	};
	return mesh.BoxCast( Ray( center, direction ), bounds.GetSize() * Scalar( 0.5f ), maxDistance, testTriangleFn );
}

// Note: The second is at the origin when it is a mesh, see CastShape
template <typename Shape>
bool CastAtShape( const Shape& first, const BoundingBox& bounds, const ColliderShape& second, const RigidTransform& secondPose, const Vec3& direction, float maxDistance, RayHit& outHit )
{
	switch( second.type )
	{
	case ColliderType::Sphere:
		return CastAt( first, Capsule( Segment( secondPose.position, secondPose.position ), second.radius ), direction, maxDistance, outHit );
	case ColliderType::Box:
		return CastAt( first, second.GetBox( secondPose ), direction, maxDistance, outHit );
	case ColliderType::Capsule:
		return CastAt( first, second.GetCapsule( secondPose ), direction, maxDistance, outHit );
	case ColliderType::Mesh:
		return CastAtMesh( first, bounds, *second.mesh, direction, maxDistance, outHit );
	case ColliderType::Hull:
		break;
	}
	return false;
}

// Note: Where the first pushes into the second the straightest, false when it moves along it or out of it
bool FindBlockingContact( const std::vector<ContactManifold>& manifolds, const Vec3& direction, RayHit& outHit )
{
	float straightest = kGrazingCos;
	bool  bBlocked    = false;
	for( const ContactManifold& manifold : manifolds )
	{
		const float into = manifold.normal.Dot( direction );
		if( into < straightest )
			continue;

		const ContactPoint* deepest = &manifold.points[0];
		for( u32 i = 1; i < manifold.pointCount; ++i )
		{
			deepest = manifold.points[i].depth > deepest->depth ? &manifold.points[i] : deepest;
		}
		straightest     = into;
		bBlocked        = true;
		outHit.distance = 0.0f;
		outHit.point    = deepest->position;
		outHit.normal   = -manifold.normal;
	}
	return bBlocked;
}

void MoveHit( const RigidTransform& pose, RayHit& inOutHit )
{
	inOutHit.point  = TransformPoint( pose, inOutHit.point );
	inOutHit.normal = TransformDirection( pose, inOutHit.normal );
}

bool RaycastMesh( const Ray& ray, float maxDistance, const CollisionMesh& mesh, RayHit& outHit )
{
	auto testTriangleFn = [&]( u32 number, float& distance ) {
		const Triangle triangle = mesh.GetTriangle( number );
		RayHit         hit;
		if( triangle.GetNormal().Dot( ray.direction ) >= 0.0f || !Raycast( ray, triangle, hit ) || hit.distance > distance )
			return false;

		distance = hit.distance;
		outHit   = hit;
		return true;
	};
	return mesh.BoxCast( ray, Vec3::V_Zero, maxDistance, testTriangleFn );
}
} // namespace

bool RaycastShape( const Ray& ray, float maxDistance, const ColliderShape& shape, const RigidTransform& pose, RayHit& outHit )
{
	RayHit hit;
	bool   bHit = false;
	switch( shape.type )
	{
	case ColliderType::Sphere:
		bHit = Raycast( ray, shape.GetSphere( pose ), hit );
		break;
	case ColliderType::Box:
		bHit = Raycast( ray, shape.GetBox( pose ), hit );
		break;
	case ColliderType::Capsule:
		bHit = Raycast( ray, shape.GetCapsule( pose ), hit );
		break;
	case ColliderType::Mesh:
		if( shape.mesh != nullptr )
		{
			const RigidTransform toMesh = Inverse( pose );
			const Ray            meshRay( TransformPoint( toMesh, ray.origin ), TransformDirection( toMesh, ray.direction ) );
			bHit = RaycastMesh( meshRay, maxDistance, *shape.mesh, hit );
			MoveHit( pose, hit );
		}
		break;
	case ColliderType::Hull:
		// Todo: Cut by the planes of its faces
		break;
	}

	if( !bHit || hit.distance > maxDistance )
		return false;

	outHit = hit;
	return true;
}

bool CastShape( const ColliderShape& first, const RigidTransform& firstPose, const Vec3& direction, float maxDistance, const ColliderShape& second, const RigidTransform& secondPose, RayHit& outHit )
{
	const bool bMesh = second.type == ColliderType::Mesh;
	if( first.type == ColliderType::Mesh || ( bMesh && second.mesh == nullptr ) )
		return false;

	std::vector<ContactManifold> manifolds;
	AddContacts( first, firstPose, second, secondPose, manifolds );
	if( FindBlockingContact( manifolds, direction, outHit ) )
		return true;

	// Note: Already touching and going free, though a mesh can still stop it further on
	if( !manifolds.empty() && !bMesh )
		return false;

	const RigidTransform toMesh         = bMesh ? Inverse( secondPose ) : RigidTransform::V_Identity;
	const RigidTransform pose           = toMesh * firstPose;
	const Vec3           localDirection = TransformDirection( toMesh, direction );
	const BoundingBox    bounds         = first.GetBounds( pose );

	RayHit hit;
	bool   bHit = false;
	switch( first.type )
	{
	case ColliderType::Sphere:
		bHit = CastAtShape( Capsule( Segment( pose.position, pose.position ), first.radius ), bounds, second, secondPose, localDirection, maxDistance, hit );
		break;
	case ColliderType::Box:
		bHit = CastAtShape( first.GetBox( pose ), bounds, second, secondPose, localDirection, maxDistance, hit );
		break;
	case ColliderType::Capsule:
		bHit = CastAtShape( first.GetCapsule( pose ), bounds, second, secondPose, localDirection, maxDistance, hit );
		break;
	case ColliderType::Mesh:
	case ColliderType::Hull:
		break;
	}
	if( !bHit )
		return false;

	if( bMesh )
	{
		MoveHit( secondPose, hit );
	}
	outHit = hit;
	return true;
}

bool ShapesTouch( const ColliderShape& first, const RigidTransform& firstPose, const ColliderShape& second, const RigidTransform& secondPose )
{
	std::vector<ContactManifold> manifolds;
	AddContacts( first, firstPose, second, secondPose, manifolds );
	return !manifolds.empty();
}
