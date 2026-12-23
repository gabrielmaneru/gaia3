#include "hullCollider.h"

#include <core/editor/debugDraw.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/physics/shapes/collisionHull.h>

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

void HullCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	if( m_Hull == nullptr )
	{
		outSupport = SupportPointInfo();
		return;
	}

	// Note: Checks them all. Going from neighbor to neighbor is only faster past 64 or so, and can stop early where a hull
	// merged faces that were nearly flat
	const std::vector<Vec3>& corners  = m_Hull->GetHull().GetCorners();
	u32                      farthest = 0;
	float                    reach    = -FLT_MAX;
	for( u32 i = 0; i < corners.size(); ++i )
	{
		const float cornerReach = corners[i].Dot( direction );
		if( cornerReach > reach )
		{
			farthest = i;
			reach    = cornerReach;
		}
	}
	outSupport = { corners[farthest], farthest };
}

Vec3 HullCollider::GetCentroid() const
{
	return m_Hull != nullptr ? m_Hull->GetMass().centroid : Vec3::V_Zero;
}

MassProperties HullCollider::GetMassProperties() const
{
	if( m_Hull != nullptr )
		return m_Hull->GetMass();

	MassProperties result;
	result.inertia = Vec3::V_One * Scalar( 0.1f );
	return result;
}

bool HullCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return m_Hull != nullptr && RaycastHull( ray, m_Hull->GetHull(), outHit ) && outHit.distance <= maxDistance;
}

void HullCollider::Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest ) const
{
	if( m_Hull == nullptr )
		return;

	// Note: Each edge once, from one of its two half-edges
	const HalfEdgeMesh& mesh = m_Hull->GetHull().GetMesh();
	for( u32 i = 0; i < mesh.GetHalfEdgeCount(); ++i )
	{
		if( i < mesh.GetHalfEdge( i ).twin )
		{
			const Vec3 from = TransformPoint( pose, mesh.GetCorner( mesh.GetHalfEdge( i ).corner ) );
			debugDraw::DrawLine( from, TransformPoint( pose, mesh.GetCorner( mesh.GetEndCorner( i ) ) ), color, bDepthTest );
		}
	}
}
