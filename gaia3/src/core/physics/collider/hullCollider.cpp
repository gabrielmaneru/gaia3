#include "hullCollider.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/scaledTransform.h>
#include <core/physics/shapes/collisionHull.h>

#include <cfloat>
#include <math.h>
#include <utility>

namespace
{
// Note: A point is inside a hull when it is behind all its planes. So the ray is inside from the last plane it enters until the first
// one it leaves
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

	// Note: Checks every corner. Walking from neighbor to neighbor is only faster with more than about 64 corners, and could stop early
	// where nearly flat faces were merged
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

void HullCollider::Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid ) const
{
	if( m_Hull != nullptr )
	{
		debugDraw::DrawConvexHull( m_Hull->GetHull(), GetMatrix44FromScaledTransform( ScaledTransform( pose ) ), color, bDepthTest, bSolid );
	}
}
