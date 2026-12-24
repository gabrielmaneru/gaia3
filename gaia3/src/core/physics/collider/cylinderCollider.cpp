#include "cylinderCollider.h"

#include <core/editor/debugDraw.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>

#include <math.h>

void CylinderCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	constexpr int   kRimPoints = 16;
	constexpr float kRimAngle  = 2.0f * kPi / kRimPoints;

	// Note: The sine of about 6 degrees, more than the tilt of GetRestingPoints
	constexpr float kStraightSin = 0.1f;

	const float across = sqrtf( direction.x * direction.x + direction.z * direction.z );
	const float length = direction.Length();
	const u32   end    = direction.y > 0.0f ? 1 : 0;

	Vec3 outward = across > 0.0f ? Vec3( direction.x / across, 0.0f, direction.z / across ) : Vec3::V_Right;
	u32  feature = end;
	if( fabsf( direction.y ) > kStraightSin * length )
	{
		const int nearest = static_cast<int>( lroundf( atan2f( outward.z, outward.x ) / kRimAngle ) );
		feature           = 2 + end * kRimPoints + static_cast<u32>( ( nearest + kRimPoints ) % kRimPoints );

		// Note: Looking at a cap, the farthest point would run around the rim with the smallest turn. These fixed points of the rim don't
		if( across < kStraightSin * length )
		{
			const float angle = static_cast<float>( nearest ) * kRimAngle;
			outward           = Vec3( cosf( angle ), 0.0f, sinf( angle ) );
		}
	}

	const Vec3 point = outward * Scalar( m_Radius ) + Vec3( 0.0f, end == 1 ? m_HalfHeight : -m_HalfHeight, 0.0f );
	outSupport       = { point, feature };
}

BoundingBox CylinderCollider::GetBounds() const
{
	const Vec3 reach( m_Radius, m_HalfHeight, m_Radius );
	return BoundingBox{ -reach, reach };
}

MassProperties CylinderCollider::GetMassProperties() const
{
	const float radiusSq = m_Radius * m_Radius;
	const float across   = radiusSq * 0.25f + m_HalfHeight * m_HalfHeight / 3.0f;

	MassProperties result;
	result.volume  = kPi * radiusSq * 2.0f * m_HalfHeight;
	result.inertia = Vec3( across, radiusSq * 0.5f, across );
	return result;
}

bool CylinderCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, GetCylinder(), outHit ) && outHit.distance <= maxDistance;
}

void CylinderCollider::SetShapeSize( const ShapeSize& size, const Vec3& scale )
{
	m_Radius     = Max( size.radius * Max( scale.x, scale.z ), kMinSize );
	m_HalfHeight = Max( size.height * scale.y * 0.5f, kMinSize );
}

Cylinder CylinderCollider::GetCylinder() const
{
	const Vec3 end( 0.0f, m_HalfHeight, 0.0f );
	return Cylinder( Segment( -end, end ), m_Radius );
}

void CylinderCollider::Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid ) const
{
	debugDraw::DrawCylinder( GetCylinder().Transformed( pose ), pose.rotation, color, bDepthTest, bSolid );
}
