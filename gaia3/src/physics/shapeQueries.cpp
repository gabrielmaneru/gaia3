#include "shapeQueries.h"

#include <math/mathDefines.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <physics/contacts/contacts.h>
#include <physics/shapes/colliderShape.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>

#include <cfloat>
#include <math.h>
#include <vector>

namespace
{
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
	return mesh.Raycast( ray, maxDistance, testTriangleFn );
}

// Note: Inside a convex solid is behind all its planes, so the ray is inside between the last one it goes in through and the
// first one it goes out of
bool RaycastHull( const Ray& ray, const ConvexHull& hull, RayHit& outHit )
{
	float enter   = 0.0f;
	float exit    = FLT_MAX;
	outHit.normal = -ray.direction;
	for( const Plane& plane : hull.GetPlanes() )
	{
		const float height = plane.GetSignedDistance( ray.origin );
		const float speed  = plane.normal.Dot( ray.direction );
		if( fabsf( speed ) < eps_6 )
		{
			if( height > 0.0f )
				return false;
			continue;
		}

		const float distance = -height / speed;
		if( speed > 0.0f )
		{
			exit = Min( exit, distance );
		}
		else if( distance > enter )
		{
			enter         = distance;
			outHit.normal = plane.normal;
		}
	}
	outHit.distance = enter;
	outHit.point    = ray.origin + ray.direction * Scalar( enter );
	return enter <= exit;
}
} // namespace

bool RaycastShape( const Ray& ray, float maxDistance, const ColliderShape& shape, const RigidTransform& pose, RayHit& outHit )
{
	const RigidTransform toShape = Inverse( pose );
	const Ray            localRay( TransformPoint( toShape, ray.origin ), TransformDirection( toShape, ray.direction ) );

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
			bHit = RaycastMesh( localRay, maxDistance, *shape.mesh, hit );
			MoveHit( pose, hit );
		}
		break;
	case ColliderType::Hull:
		for( u32 i = 0; shape.hull != nullptr && i < shape.hull->GetPieces().size(); ++i )
		{
			RayHit pieceHit;
			if( RaycastHull( localRay, shape.hull->GetPieces()[i], pieceHit ) && ( !bHit || pieceHit.distance < hit.distance ) )
			{
				bHit = true;
				hit  = pieceHit;
			}
		}
		MoveHit( pose, hit );
		break;
	}

	if( !bHit || hit.distance > maxDistance )
		return false;

	outHit = hit;
	return true;
}

bool ShapesTouch( const ColliderShape& first, const RigidTransform& firstPose, const ColliderShape& second, const RigidTransform& secondPose )
{
	std::vector<ContactManifold> manifolds;
	AddContacts( first, firstPose, second, secondPose, manifolds );
	return !manifolds.empty();
}
