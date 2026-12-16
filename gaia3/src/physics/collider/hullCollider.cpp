#include "hullCollider.h"

#include <math/mathDefines.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <physics/shapes/collisionHull.h>

#include <cfloat>
#include <math.h>
#include <utility>

namespace
{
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

HullCollider::HullCollider( shared<const CollisionHull> hull )
    : m_Hull( std::move( hull ) )
{
}

Vec3 HullCollider::GetSupportPoint( const Vec3& direction ) const
{
	const RigidTransform pose = GetPose();
	if( m_Hull == nullptr )
		return pose.position;

	// Note: Checks them all. Going from neighbor to neighbor is only faster past 64 or so, and can stop early where a hull
	// merged faces that were nearly flat
	const Vec3               local    = pose.rotation.Inverse().Rotate( direction );
	const std::vector<Vec3>& corners  = m_Hull->GetHull().GetCorners();
	u64                      farthest = 0;
	float                    reach    = -FLT_MAX;
	for( u64 i = 0; i < corners.size(); ++i )
	{
		const float cornerReach = corners[i].Dot( local );
		if( cornerReach > reach )
		{
			farthest = i;
			reach    = cornerReach;
		}
	}
	return TransformPoint( pose, corners[farthest] );
}

bool HullCollider::GetFaceToward( const Vec3& direction, ShapeFace& outFace ) const
{
	if( m_Hull == nullptr )
		return false;

	const RigidTransform      pose   = GetPose();
	const Vec3                local  = pose.rotation.Inverse().Rotate( direction );
	const std::vector<Plane>& planes = m_Hull->GetHull().GetPlanes();
	outFace.index                    = 0;
	for( u32 i = 1; i < planes.size(); ++i )
	{
		outFace.index = planes[i].normal.Dot( local ) > planes[outFace.index].normal.Dot( local ) ? i : outFace.index;
	}

	outFace.normal  = TransformDirection( pose, planes[outFace.index].normal );
	outFace.corners = m_Hull->GetHull().GetMesh().GetFacePoints( outFace.index );
	for( Vec3& corner : outFace.corners )
	{
		corner = TransformPoint( pose, corner );
	}
	return true;
}

Vec3 HullCollider::GetInertia( float mass ) const
{
	return m_Hull != nullptr ? m_Hull->GetMass().inertia * Scalar( mass ) : Vec3::V_One * Scalar( 0.1f * mass );
}

bool HullCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	if( m_Hull == nullptr )
		return false;

	const RigidTransform pose    = GetPose();
	const RigidTransform toLocal = Inverse( pose );
	const Ray            localRay( TransformPoint( toLocal, ray.origin ), TransformDirection( toLocal, ray.direction ) );
	if( !RaycastHull( localRay, m_Hull->GetHull(), outHit ) || outHit.distance > maxDistance )
		return false;

	outHit.point  = TransformPoint( pose, outHit.point );
	outHit.normal = TransformDirection( pose, outHit.normal );
	return true;
}
